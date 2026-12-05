//! Bake packages (`forma.bake/1`): verified motion handed to the worker's `motion.push`,
//! `physics.push` and `events.push`.
//!
//! A package is a directory holding `bake.json` and `keys.bin`. It is relocatable (only
//! plain file names inside the directory are referenced) and sealed: every buffer carries
//! its size and sha256, and the worker derives push ids from the sha256 of `bake.json`, so
//! re-pushing the same package is a no-op. See `docs/world/schema/bake_package.md`.

use std::path::{Path, PathBuf};

use super::buffers::{plain_name, BufWriter, Buffers};
use super::schema::{
    BakeArmatureEntry, BakeEvent, BakeManifest, BakeObjectsEntry, BakeProvenance, BufferEntry,
    LintSummary, BAKE_SCHEMA,
};
use super::sha256::sha256_hex;
use crate::math::{Pose, Quat, V3};
use crate::skeleton::{MotionClip, Skeleton};
use crate::types::{Report, Severity, Trajectory};
use crate::{Result, WorldError};

/// Bone keys for one armature. All arrays are `[frame][bone]`.
#[derive(Clone, Debug, PartialEq)]
pub struct ArmatureKeys {
    /// Armature object name in the Blender scene.
    pub object: String,
    /// Take name; becomes part of the Action / NLA strip name.
    pub take: String,
    pub bones: Vec<String>,
    /// Host-timeline frames, strictly increasing.
    pub frames: Vec<i32>,
    /// Bone rotation in its rest frame (pose-bone rotation).
    pub rot: Vec<Vec<Quat>>,
    /// Bone translation in its rest frame, armature-space metres (pose-bone location).
    pub loc: Vec<Vec<V3>>,
    /// Per-frame rigid `world_from_armature` (root motion), when the take moves the object.
    pub root: Option<Vec<Pose>>,
    /// `rest_fingerprint` from the pull; the push refuses when the rest pose changed.
    pub rest_fingerprint: Option<String>,
}

/// Rigid world poses of objects (`poses[frame][object]`).
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectTracks {
    pub names: Vec<String>,
    pub frames: Vec<i32>,
    pub poses: Vec<Vec<Pose>>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BakePackage {
    pub fps: f64,
    pub armatures: Vec<ArmatureKeys>,
    pub objects: Option<ObjectTracks>,
    /// Timeline markers (`events.push` prefixes them with `FX:`).
    pub events: Vec<BakeEvent>,
    pub provenance: BakeProvenance,
}

/// What `write_bake` wrote.
#[derive(Clone, Debug)]
pub struct BakeInfo {
    pub dir: PathBuf,
    /// sha256 of `bake.json` (the package identity the worker uses).
    pub manifest_sha256: String,
    pub buffers: Vec<BufferEntry>,
    pub bytes: u64,
}

fn bad(msg: impl Into<String>) -> WorldError {
    WorldError::Invalid(msg.into())
}

impl LintSummary {
    pub fn from_report(r: &Report) -> Self {
        let mut codes: Vec<String> = r.findings.iter().map(|f| f.code.clone()).collect();
        codes.sort();
        codes.dedup();
        LintSummary {
            worst: match r.worst() {
                Severity::Pass => "pass",
                Severity::Warn => "warn",
                Severity::Fail => "fail",
            }
            .into(),
            fails: r.fails(),
            warns: r
                .findings
                .iter()
                .filter(|f| f.severity == Severity::Warn)
                .count(),
            codes,
        }
    }
}

impl ArmatureKeys {
    /// Keys for `object` from a clip. Joint names become bone names. `with_root` keys the
    /// armature object from `PoseFrame::root` (root motion); otherwise the object stays put.
    pub fn from_clip(
        object: &str,
        take: &str,
        skeleton: &Skeleton,
        clip: &MotionClip,
        with_root: bool,
        rest_fingerprint: Option<String>,
    ) -> Result<Self> {
        let nb = skeleton.joints.len();
        if clip
            .frames
            .iter()
            .any(|f| f.rot.len() != nb || f.loc.len() != nb)
        {
            return Err(bad("clip frames do not match the skeleton's joint count"));
        }
        let frames = (0..clip.frames.len())
            .map(|i| {
                i32::try_from(i)
                    .ok()
                    .and_then(|i| clip.frame_start.checked_add(i))
                    .ok_or_else(|| bad("frame number overflows"))
            })
            .collect::<Result<Vec<_>>>()?;
        Ok(Self {
            object: object.to_string(),
            take: take.to_string(),
            bones: skeleton.joints.iter().map(|j| j.name.clone()).collect(),
            frames,
            rot: clip.frames.iter().map(|f| f.rot.clone()).collect(),
            loc: clip.frames.iter().map(|f| f.loc.clone()).collect(),
            root: with_root.then(|| clip.frames.iter().map(|f| f.root).collect()),
            rest_fingerprint,
        })
    }
}

impl ObjectTracks {
    /// Tracks from a trajectory whose first frame is host frame `frame_start`.
    pub fn from_trajectory(tr: &Trajectory, frame_start: i32) -> Result<Self> {
        let frames = (0..tr.frames.len())
            .map(|i| {
                i32::try_from(i)
                    .ok()
                    .and_then(|i| frame_start.checked_add(i))
                    .ok_or_else(|| bad("frame number overflows"))
            })
            .collect::<Result<Vec<_>>>()?;
        Ok(Self {
            names: tr.names.clone(),
            frames,
            poses: tr.frames.clone(),
        })
    }
}

fn check_frames(frames: &[i32], what: &str) -> Result<()> {
    if frames.is_empty() {
        return Err(bad(format!("{what}: no frames")));
    }
    if frames.windows(2).any(|w| w[1] <= w[0]) {
        return Err(bad(format!("{what}: frames must be strictly increasing")));
    }
    Ok(())
}

fn check_names(names: &[String], what: &str) -> Result<()> {
    let mut s: Vec<&String> = names.iter().collect();
    s.sort();
    if s.windows(2).any(|w| w[0] == w[1]) {
        return Err(bad(format!("{what}: duplicate names")));
    }
    Ok(())
}

fn push_pose(out: &mut Vec<f64>, p: &Pose) -> Result<()> {
    if !p.is_finite() {
        return Err(bad("non-finite pose"));
    }
    let m = p.to_mat4();
    // glam is column-major; the file is row-major.
    for r in 0..4 {
        for c in 0..4 {
            out.push(m.col(c)[r]);
        }
    }
    Ok(())
}

fn pose_from_rows(m: &[f64], what: &str) -> Result<Pose> {
    let a = super::load::Affine::from_m16(m, what)?;
    let k = a.k;
    let ortho = (k[0][0] - 1.0)
        .abs()
        .max((k[1][1] - 1.0).abs())
        .max((k[2][2] - 1.0).abs());
    let shear = k[0][1].abs().max(k[0][2].abs()).max(k[1][2].abs());
    if a.degenerate || a.mirrored || ortho > 1e-5 || shear > 1e-5 {
        return Err(bad(format!("{what}: matrices must be rigid")));
    }
    if m[12..16] != [0.0, 0.0, 0.0, 1.0] {
        return Err(bad(format!("{what}: bottom row must be 0 0 0 1")));
    }
    Ok(a.pose)
}

/// Write `pkg` into `dir` (created if needed): `bake.json` + `keys.bin`. Existing files of
/// those names are replaced; nothing else in `dir` is touched.
pub fn write_bake(dir: &Path, pkg: &BakePackage) -> Result<BakeInfo> {
    if !(pkg.fps.is_finite() && pkg.fps > 0.0) {
        return Err(bad("fps must be positive"));
    }
    let mut w = BufWriter::new("keys.bin");
    let mut arms = Vec::new();
    let mut starts = Vec::new();
    let mut seen = Vec::new();
    for a in &pkg.armatures {
        let what = format!("armature {:?}", a.object);
        check_frames(&a.frames, &what)?;
        check_names(&a.bones, &what)?;
        if seen.contains(&(&a.object, &a.take)) {
            return Err(bad(format!("{what}: take {:?} appears twice", a.take)));
        }
        seen.push((&a.object, &a.take));
        let (nf, nb) = (a.frames.len(), a.bones.len());
        if a.rot.len() != nf || a.loc.len() != nf {
            return Err(bad(format!("{what}: frame count mismatch")));
        }
        let mut rot = Vec::with_capacity(nf * nb * 4);
        let mut loc = Vec::with_capacity(nf * nb * 3);
        for (fr, fl) in a.rot.iter().zip(&a.loc) {
            if fr.len() != nb || fl.len() != nb {
                return Err(bad(format!("{what}: bone count mismatch")));
            }
            for q in fr {
                let n = q.length();
                if !n.is_finite() || (n - 1.0).abs() > 1e-3 {
                    return Err(bad(format!("{what}: rotations must be unit quaternions")));
                }
                let q = *q / n;
                rot.extend_from_slice(&[q.w, q.x, q.y, q.z]);
            }
            for v in fl {
                if !v.is_finite() {
                    return Err(bad(format!("{what}: non-finite location")));
                }
                loc.extend_from_slice(&[v.x, v.y, v.z]);
            }
        }
        let root = match &a.root {
            Some(r) => {
                if r.len() != nf {
                    return Err(bad(format!("{what}: root frame count mismatch")));
                }
                let mut v = Vec::with_capacity(nf * 16);
                for p in r {
                    push_pose(&mut v, p)?;
                }
                Some(w.f64s(&v, vec![nf as u64, 4, 4]))
            }
            None => None,
        };
        starts.push(a.frames[0]);
        arms.push(BakeArmatureEntry {
            object: a.object.clone(),
            take: a.take.clone(),
            bones: a.bones.clone(),
            frames: w.i32s(&a.frames, vec![nf as u64]),
            rotation: w.f64s(&rot, vec![nf as u64, nb as u64, 4]),
            location: w.f64s(&loc, vec![nf as u64, nb as u64, 3]),
            root,
            rest_fingerprint: a.rest_fingerprint.clone(),
        });
    }
    let objects = match &pkg.objects {
        Some(o) => {
            check_frames(&o.frames, "objects")?;
            check_names(&o.names, "objects")?;
            let (nf, n) = (o.frames.len(), o.names.len());
            if o.poses.len() != nf || o.poses.iter().any(|f| f.len() != n) {
                return Err(bad("objects: pose array does not match frames × names"));
            }
            let mut v = Vec::with_capacity(nf * n * 16);
            for p in o.poses.iter().flatten() {
                push_pose(&mut v, p)?;
            }
            starts.push(o.frames[0]);
            Some(BakeObjectsEntry {
                names: o.names.clone(),
                frames: w.i32s(&o.frames, vec![nf as u64]),
                matrices: w.f64s(&v, vec![nf as u64, n as u64, 4, 4]),
            })
        }
        None => None,
    };
    for e in &pkg.events {
        if e.name.is_empty() {
            return Err(bad("events need a name"));
        }
    }
    starts.extend(pkg.events.iter().map(|e| e.frame));
    let frame_start = starts.iter().copied().min().unwrap_or(0);
    std::fs::create_dir_all(dir)?;
    let buffers = vec![BufferEntry {
        name: w.name.clone(),
        bytes: w.bytes.len() as u64,
        sha256: sha256_hex(&w.bytes),
    }];
    let manifest = BakeManifest {
        schema: BAKE_SCHEMA.into(),
        fps: pkg.fps,
        frame_start,
        provenance: pkg.provenance.clone(),
        buffers: buffers.clone(),
        armatures: arms,
        objects,
        events: pkg.events.clone(),
    };
    let json = serde_json::to_vec_pretty(&manifest)?;
    // Buffer first: a reader never sees a manifest whose buffer is missing.
    write_atomic(&dir.join(&w.name), &w.bytes)?;
    write_atomic(&dir.join("bake.json"), &json)?;
    Ok(BakeInfo {
        dir: dir.to_path_buf(),
        manifest_sha256: sha256_hex(&json),
        bytes: (w.bytes.len() + json.len()) as u64,
        buffers,
    })
}

fn write_atomic(path: &Path, data: &[u8]) -> Result<()> {
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    let tmp = PathBuf::from(tmp);
    std::fs::write(&tmp, data)?;
    std::fs::rename(&tmp, path)?;
    Ok(())
}

/// Read and verify a package directory (or its `bake.json`).
pub fn read_bake(path: &Path) -> Result<BakePackage> {
    let mpath = if path.is_dir() {
        path.join("bake.json")
    } else {
        path.to_path_buf()
    };
    let dir = mpath
        .parent()
        .ok_or_else(|| bad("bake.json has no parent directory"))?;
    let text = std::fs::read(&mpath)
        .map_err(|e| WorldError::NotFound(format!("{}: {e}", mpath.display())))?;
    let m: BakeManifest = serde_json::from_slice(&text)?;
    if m.schema != BAKE_SCHEMA {
        return Err(bad(format!(
            "bake schema is {:?}, expected {BAKE_SCHEMA:?}",
            m.schema
        )));
    }
    if m.buffers.iter().any(|b| !plain_name(&b.name)) {
        return Err(bad("buffer names must be plain file names"));
    }
    let bufs = Buffers::load(dir, &m.buffers)?;
    let frames_of = |r, what: &str| -> Result<Vec<i32>> {
        let f: Vec<i32> = bufs
            .ints(r, what, &[])?
            .into_iter()
            .map(|x| i32::try_from(x).map_err(|_| bad("frame out of range")))
            .collect::<Result<_>>()?;
        check_frames(&f, what)?;
        Ok(f)
    };
    let mut armatures = Vec::new();
    for a in &m.armatures {
        let what = format!("armature {:?}", a.object);
        check_names(&a.bones, &what)?;
        let frames = frames_of(&a.frames, &what)?;
        let (nf, nb) = (frames.len() as u64, a.bones.len() as u64);
        if Buffers::len0(&a.rotation) as u64 != nf || Buffers::len0(&a.location) as u64 != nf {
            return Err(bad(format!("{what}: frame count mismatch")));
        }
        let r = bufs.floats(&a.rotation, &what, &[nb, 4])?;
        let l = bufs.floats(&a.location, &what, &[nb, 3])?;
        let mut quats = r
            .chunks_exact(4)
            .map(|c| Quat::from_xyzw(c[1], c[2], c[3], c[0]));
        let mut locs = l.chunks_exact(3).map(|c| V3::new(c[0], c[1], c[2]));
        let mut rot = Vec::new();
        let mut loc = Vec::new();
        for _ in 0..nf {
            let fr: Vec<Quat> = quats.by_ref().take(nb as usize).collect();
            if fr.iter().any(|q| (q.length() - 1.0).abs() > 1e-3) {
                return Err(bad(format!("{what}: rotations must be unit quaternions")));
            }
            rot.push(fr.into_iter().map(|q| q.normalize()).collect());
            loc.push(locs.by_ref().take(nb as usize).collect());
        }
        let root = match &a.root {
            Some(r) => {
                if Buffers::len0(r) as u64 != nf {
                    return Err(bad(format!("{what}: root frame count mismatch")));
                }
                let v = bufs.floats(r, &what, &[4, 4])?;
                Some(
                    v.chunks_exact(16)
                        .map(|m| pose_from_rows(m, &what))
                        .collect::<Result<Vec<_>>>()?,
                )
            }
            None => None,
        };
        armatures.push(ArmatureKeys {
            object: a.object.clone(),
            take: a.take.clone(),
            bones: a.bones.clone(),
            frames,
            rot,
            loc,
            root,
            rest_fingerprint: a.rest_fingerprint.clone(),
        });
    }
    let objects = match &m.objects {
        Some(o) => {
            check_names(&o.names, "objects")?;
            let frames = frames_of(&o.frames, "objects")?;
            let n = o.names.len();
            if Buffers::len0(&o.matrices) != frames.len() {
                return Err(bad("objects: frame count mismatch"));
            }
            let v = bufs.floats(&o.matrices, "objects", &[n as u64, 4, 4])?;
            let flat = v
                .chunks_exact(16)
                .map(|m| pose_from_rows(m, "objects"))
                .collect::<Result<Vec<_>>>()?;
            let poses = if n == 0 {
                vec![Vec::new(); frames.len()]
            } else {
                flat.chunks_exact(n).map(<[Pose]>::to_vec).collect()
            };
            Some(ObjectTracks {
                names: o.names.clone(),
                frames,
                poses,
            })
        }
        None => None,
    };
    Ok(BakePackage {
        fps: m.fps,
        armatures,
        objects,
        events: m.events,
        provenance: m.provenance,
    })
}

#[cfg(test)]
mod tests {
    use super::pose_from_rows;

    #[test]
    fn rejects_scaled_matrix() {
        let mut m = [0.0; 16];
        m[0] = 2.0;
        m[5] = 1.0;
        m[10] = 1.0;
        m[15] = 1.0;
        assert!(pose_from_rows(&m, "t").is_err());
        m[0] = 1.0;
        assert!(pose_from_rows(&m, "t").is_ok());
    }
}
