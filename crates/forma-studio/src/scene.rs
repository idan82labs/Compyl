//! The session's scene as the engine renderer sees it: the working copy pulled through the
//! bridge with sampled animation (baked motion, simulated props, animated cameras and
//! lights), session-only placements on top, and Blender's colour-management settings.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use forma_world::bridge::load::{load_scene, LoadedScene};
use forma_world::bridge::worker::Worker;
use forma_world::film::FrameScene;
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options};
use forma_world::math::{Pose, V3};
use forma_world::surface::session::{pose_of, Session, WORK_BLEND};
use forma_world::surface::shot::ShotError;
use forma_world::types::Trajectory;
use forma_world::WorldError;
use serde_json::{json, Value};

/// Result type of this crate's surface-facing functions.
pub type R<T> = Result<T, ShotError>;

pub fn err(code: &str, msg: impl Into<String>) -> ShotError {
    ShotError::new(code, msg)
}

pub fn world_err(e: WorldError) -> ShotError {
    ShotError::from(e)
}

pub fn io_err(what: &str, e: impl std::fmt::Display) -> ShotError {
    err("IO", format!("{what}: {e}"))
}

/// Blender's colour management and the features the engine cannot draw (`studio.view`).
#[derive(Clone, Debug)]
pub struct View {
    pub raw: Value,
}

impl View {
    pub fn fetch(w: &mut Worker) -> R<View> {
        let r = w
            .call("studio.view", json!({}))
            .map_err(|e| world_err(e.into()))?;
        Ok(View { raw: r.data })
    }
    pub fn frame_range(&self) -> (i32, i32) {
        let a = self.raw["frame_range"][0].as_i64().unwrap_or(1) as i32;
        let b = self.raw["frame_range"][1].as_i64().unwrap_or(i64::from(a)) as i32;
        (a, b.max(a))
    }
    /// Full output resolution (before `resolution_percentage`).
    pub fn resolution(&self) -> [u32; 2] {
        [
            self.raw["resolution"][0].as_u64().unwrap_or(1920) as u32,
            self.raw["resolution"][1].as_u64().unwrap_or(1080) as u32,
        ]
    }
    pub fn percentage(&self) -> u32 {
        self.raw["resolution_percentage"].as_u64().unwrap_or(100) as u32
    }
    pub fn exposure(&self) -> f64 {
        self.raw["exposure"].as_f64().unwrap_or(0.0)
    }
    pub fn view_transform(&self) -> &str {
        self.raw["view_transform"].as_str().unwrap_or("?")
    }
    pub fn fps(&self) -> f64 {
        self.raw["fps"].as_f64().unwrap_or(24.0)
    }
    /// True when Blender's display transform is plain sRGB "Standard" (exposure, clamp,
    /// sRGB encoding), which the engine applies itself; otherwise Blender converts.
    pub fn standard(&self) -> bool {
        self.view_transform() == "Standard"
            && matches!(self.raw["look"].as_str(), Some("None") | Some("") | None)
            && (self.raw["gamma"].as_f64().unwrap_or(1.0) - 1.0).abs() < 1e-6
            && !self.raw["use_curve_mapping"].as_bool().unwrap_or(false)
            && self.raw["display_device"].as_str().unwrap_or("sRGB") == "sRGB"
    }
    pub fn film_transparent(&self) -> bool {
        self.raw["film_transparent"].as_bool().unwrap_or(false)
    }
    /// `(code, subject, value)` of every scene feature the engine cannot draw.
    pub fn unsupported(&self) -> Vec<(String, String, f64)> {
        self.raw["unsupported"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|u| {
                (
                    u["code"].as_str().unwrap_or("?").to_string(),
                    u["subject"].as_str().unwrap_or("").to_string(),
                    u["value"].as_f64().unwrap_or(0.0),
                )
            })
            .collect()
    }
}

/// Round half to even (numpy / Python `round`), so frame picks equal Blender's.
fn round_even(x: f64) -> i64 {
    let r = x.round();
    if (x - x.trunc()).abs() == 0.5 && (r as i64) % 2 != 0 {
        (r - x.signum()) as i64
    } else {
        r as i64
    }
}

/// `render.proof`'s automatic frames: up to `n` evenly spread over the range.
pub fn auto_frames(a: i32, b: i32, n: usize) -> Vec<i32> {
    if b <= a {
        return vec![a];
    }
    let k = n.min((b - a + 1) as usize).max(1);
    let mut v: Vec<i32> = (0..k)
        .map(|i| {
            let t = if k == 1 {
                0.0
            } else {
                i as f64 / (k - 1) as f64
            };
            round_even(f64::from(a) + t * f64::from(b - a)) as i32
        })
        .collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// Frame spec as Blender's `frames_from_spec`: `auto`/`all`, `12`, `1-48`, `1-48x2`,
/// `1,12,24`; more than `cap` frames are thinned evenly.
pub fn frames_from_spec(spec: &str, a: i32, b: i32, cap: usize) -> R<Vec<i32>> {
    let bad = || {
        err(
            "BAD_ARG",
            format!("frames '{spec}'; frames=auto, 12, 1-48, 1-48x2 or 1,12,24"),
        )
    };
    let mut fr: Vec<i32> = Vec::new();
    if matches!(spec, "auto" | "all" | "") {
        fr.extend(a..=b);
    } else {
        for part in spec.split(',') {
            let part = part.trim();
            let (part, step) = match part.split_once('x') {
                Some((p, st)) => (p, st.trim().parse::<i32>().map_err(|_| bad())?.max(1)),
                None => (part, 1),
            };
            if let Some(i) = part.get(1..).and_then(|t| t.find('-')).map(|i| i + 1) {
                let lo: i32 = part[..i].trim().parse().map_err(|_| bad())?;
                let hi: i32 = part[i + 1..].trim().parse().map_err(|_| bad())?;
                let mut f = lo;
                while f <= hi {
                    fr.push(f);
                    f += step;
                }
            } else if !part.is_empty() {
                fr.push(part.parse().map_err(|_| bad())?);
            }
        }
    }
    fr.sort_unstable();
    fr.dedup();
    if fr.is_empty() {
        return Err(bad());
    }
    if fr.len() > cap {
        let n = fr.len();
        let mut pick: Vec<i32> = (0..cap)
            .map(|i| {
                let t = if cap == 1 {
                    0.0
                } else {
                    i as f64 * (n - 1) as f64 / (cap - 1) as f64
                };
                fr[round_even(t) as usize]
            })
            .collect();
        pick.sort_unstable();
        pick.dedup();
        fr = pick;
    }
    Ok(fr)
}

/// `(len, mtime ns)` of the working copy: changes whenever a push saved it.
fn work_stamp(dir: &Path) -> String {
    std::fs::metadata(dir.join(WORK_BLEND))
        .ok()
        .and_then(|m| {
            let t = m
                .modified()
                .ok()?
                .duration_since(std::time::UNIX_EPOCH)
                .ok()?;
            Some(format!("{}_{}", m.len(), t.as_nanos()))
        })
        .unwrap_or_else(|| "nowork".into())
}

/// Pulls the open file with every object, camera and armature sampled over `[a, b]` into
/// `<dir>/<rel>` (reused when it already exists) and loads it.
pub fn pull_range(w: &mut Worker, dir: &Path, rel: &str, a: i32, b: i32) -> R<LoadedScene> {
    let path = dir.join(rel);
    if !path.join("scene.json").exists() {
        let _ = std::fs::remove_dir_all(&path);
        w.pull(
            rel,
            json!({"detail": "full",
                   "samples": {"frames": [a, b], "objects": "all", "armatures": true}}),
        )
        .map_err(|e| world_err(e.into()))?;
    }
    load_scene(&path).map_err(world_err)
}

/// Pull directory of the session's current state for frames `[a, b]`.
pub fn session_pull_rel(dir: &Path, a: i32, b: i32) -> String {
    format!("renders/engine/pull/{}_{a}_{b}", work_stamp(dir))
}

/// Session-only placements (not written into the file) as a constant trajectory over
/// `[a, b]`, so they override the pulled poses on every rendered frame.
pub fn placements_trajectory(s: &Session, a: i32, b: i32) -> Option<Trajectory> {
    let ps: Vec<(String, Pose)> = s
        .state
        .placements
        .iter()
        .filter(|p| p.written != "blend")
        .map(|p| (p.body.clone(), pose_of(&p.object_pose)))
        .collect();
    trajectory_of(&ps, a, b)
}

pub fn trajectory_of(ps: &[(String, Pose)], a: i32, b: i32) -> Option<Trajectory> {
    if ps.is_empty() {
        return None;
    }
    let row: Vec<Pose> = ps.iter().map(|(_, p)| *p).collect();
    Some(Trajectory {
        fps: 24.0,
        names: ps.iter().map(|(n, _)| n.clone()).collect(),
        frames: vec![row; (b - a + 1).max(1) as usize],
        events: Vec::new(),
        how: None,
    })
}

/// A pulled scene ready to produce frames.
pub struct Shot {
    pub scene: Arc<LoadedScene>,
    pub view: View,
    pub poses: Option<Trajectory>,
    pub first: i32,
    /// The pull directory the scene came from: the key under which a resident process
    /// (MCP server) keeps this scene and its prepared BVH between calls (`None`: not kept).
    pub key: Option<PathBuf>,
}

impl Shot {
    pub fn builder(&self) -> R<FrameBuilder<'_>> {
        FrameBuilder::new(
            &self.scene,
            Options {
                trajectory_frame_start: Some(self.first),
                ..Options::default()
            },
        )
        .map_err(world_err)
    }

    /// The frame at `frame`, rendered at `size` (`None` = the scene's output size).
    pub fn frame(&self, b: &FrameBuilder<'_>, frame: i32, size: Option<[u32; 2]>) -> R<FrameScene> {
        let mut fs = b
            .frame(FrameInputs {
                frame,
                object_poses: self.poses.as_ref(),
                characters: &[],
                camera: CameraChoice::Scene,
            })
            .map_err(world_err)?;
        if let Some(sz) = size {
            fs.camera.resolution = sz;
        }
        Ok(fs)
    }

    /// Object names that make up the subject: an armature's skinned meshes, or the object.
    pub fn subject_objects(&self, subject: Option<&str>) -> Vec<String> {
        let Some(name) = subject.map(str::to_string).or_else(|| self.auto_subject()) else {
            return Vec::new();
        };
        let skins: Vec<String> = self
            .scene
            .skinned
            .iter()
            .filter(|m| m.armature == name)
            .map(|m| m.object.clone())
            .collect();
        if !skins.is_empty() {
            return skins;
        }
        if self.scene.object(&name).is_some() || self.scene.skinned.iter().any(|m| m.object == name)
        {
            return vec![name];
        }
        // A body name of the session that is a child object: keep it as is.
        vec![name]
    }

    /// `shotcheck.auto_subject`: the only armature, else the largest non-slab mesh.
    pub fn auto_subject(&self) -> Option<String> {
        if self.scene.rigs.len() == 1 {
            return Some(self.scene.rigs[0].object.clone());
        }
        let mut best: Option<(f64, String)> = None;
        for o in &self.scene.objects {
            if !o.visible_render || o.mesh.verts.is_empty() {
                continue;
            }
            let (mut lo, mut hi) = (V3::splat(f64::MAX), V3::splat(f64::MIN));
            for v in &o.mesh.verts {
                let p = o.pose.transform_point(*v);
                lo = lo.min(p);
                hi = hi.max(p);
            }
            let d = hi - lo;
            if d.min_element() < 1e-6 || d.z < 0.05 * d.x.max(d.y) {
                continue;
            }
            let vol = d.x * d.y * d.z;
            if best.as_ref().is_none_or(|(b, _)| vol > *b) {
                best = Some((vol, o.name.clone()));
            }
        }
        best.map(|(_, n)| n)
    }
}

/// The last pulled scene, kept while the process lives (an MCP server keeps it between
/// calls; a CLI call is a new process and loads the pull from disk): (session dir, working
/// copy stamp, frame range, pull dir, scene).
type Resident = (PathBuf, String, i32, i32, PathBuf, Arc<LoadedScene>);
static RESIDENT_SCENE: std::sync::Mutex<Option<Resident>> = std::sync::Mutex::new(None);

/// The session's shot over frames `[a, b]` (pull cached by working-copy state on disk, and
/// in memory while the process lives: a resident pull whose range covers `[a, b]` is used).
pub fn session_shot(s: &mut Session, view: View, a: i32, b: i32) -> R<Shot> {
    let dir: PathBuf = s.dir.clone();
    let stamp = work_stamp(&dir);
    let cached = RESIDENT_SCENE.lock().ok().and_then(|g| {
        g.as_ref()
            .filter(|(d, st, ra, rb, k, _)| {
                *d == dir && *st == stamp && *ra <= a && b <= *rb && k.join("scene.json").is_file()
            })
            .map(|(_, _, ra, rb, k, sc)| (*ra, *rb, k.clone(), Arc::clone(sc)))
    });
    let (ra, rb, key, scene) = match cached {
        Some(c) => c,
        None => {
            let rel = session_pull_rel(&dir, a, b);
            let key = dir.join(&rel);
            let w = s.worker().map_err(world_err)?;
            let sc = Arc::new(pull_range(w, &dir, &rel, a, b)?);
            if let Ok(mut g) = RESIDENT_SCENE.lock() {
                *g = Some((dir.clone(), stamp, a, b, key.clone(), Arc::clone(&sc)));
            }
            (a, b, key, sc)
        }
    };
    Ok(Shot {
        scene,
        view,
        poses: placements_trajectory(s, ra, rb),
        first: ra,
        key: Some(key),
    })
}

/// The proof size Blender uses for a `width`-pixel proof of a `res` output.
pub fn proof_size(res: [u32; 2], width: u32) -> [u32; 2] {
    let pct = ((100.0 * f64::from(width) / f64::from(res[0].max(1))).round() as u32).clamp(1, 100);
    [res[0] * pct / 100, res[1] * pct / 100]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_like_blender() {
        assert_eq!(auto_frames(1, 218, 6), vec![1, 44, 88, 131, 175, 218]);
        assert_eq!(auto_frames(1, 3, 6), vec![1, 2, 3]);
        assert_eq!(auto_frames(5, 5, 6), vec![5]);
        assert_eq!(
            frames_from_spec("1-5,9", 1, 10, 48).expect("spec"),
            vec![1, 2, 3, 4, 5, 9]
        );
        assert_eq!(
            frames_from_spec("1-9x4", 1, 10, 48).expect("spec"),
            vec![1, 5, 9]
        );
        assert_eq!(frames_from_spec("12", 1, 10, 48).expect("spec"), vec![12]);
        assert_eq!(
            frames_from_spec("1-100", 1, 100, 3).expect("cap"),
            vec![1, 51, 100]
        );
        assert!(frames_from_spec("a-b", 1, 10, 48).is_err());
        assert_eq!(proof_size([960, 540], 320), [316, 178]);
        assert_eq!(round_even(2.5), 2);
        assert_eq!(round_even(3.5), 4);
    }
}
