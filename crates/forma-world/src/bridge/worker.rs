//! Supervisor for the Blender worker process (`blender/forma_bridge/worker.py`).
//!
//! The worker speaks JSON lines on stdin/stdout (`{"id","cmd","args"}` in,
//! `{"id","ok","data","warnings","artifacts","error"?}` out) and is confined to one job
//! directory. This module starts it, sends commands with a timeout, and restarts it when it
//! crashes or hangs: the command that was running fails with a *retryable* error, the
//! last `scene.open` is replayed from disk, and in-memory edits since the last save are
//! gone (the error says so).
//!
//! Which program runs the worker:
//! * `FORMA_BLENDER=/path/to/blender` → `blender -b --factory-startup -Y -q
//!   --python-exit-code 1 --python worker.py -- --job-dir DIR` (`-Y` disables auto-run
//!   scripts and Python drivers in opened files);
//! * else `FORMA_BLENDER_PY=/path/to/python` (an interpreter with the `bpy` module) →
//!   `python -I worker.py --job-dir DIR`.
//!
//! The script path is `FORMA_BRIDGE_SCRIPT`, else the in-repo
//! `blender/forma_bridge/worker.py`.

use std::collections::VecDeque;
use std::ffi::OsString;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::{json, Value};

use super::load::{load_scene, LoadedScene};
use crate::WorldError;

const STDERR_TAIL_LINES: usize = 60;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorkerKind {
    /// A Blender executable running the script in background mode.
    Blender,
    /// A Python interpreter with the `bpy` module.
    Python,
}

#[derive(Clone, Debug)]
pub struct WorkerConfig {
    pub kind: WorkerKind,
    pub program: PathBuf,
    pub script: PathBuf,
    /// Every path the worker reads or writes must resolve inside this directory.
    pub job_dir: PathBuf,
    /// Extra read-only roots (e.g. a shared asset library).
    pub read_roots: Vec<PathBuf>,
    pub startup_timeout: Duration,
    pub call_timeout: Duration,
    /// Extra environment for the child.
    pub env: Vec<(String, String)>,
}

impl WorkerConfig {
    pub fn blender(program: impl Into<PathBuf>, job_dir: impl Into<PathBuf>) -> Self {
        Self::new(WorkerKind::Blender, program.into(), job_dir.into())
    }

    pub fn python(program: impl Into<PathBuf>, job_dir: impl Into<PathBuf>) -> Self {
        Self::new(WorkerKind::Python, program.into(), job_dir.into())
    }

    fn new(kind: WorkerKind, program: PathBuf, job_dir: PathBuf) -> Self {
        Self {
            kind,
            program,
            script: default_script(),
            job_dir,
            read_roots: Vec::new(),
            startup_timeout: Duration::from_secs(90),
            call_timeout: Duration::from_secs(300),
            env: Vec::new(),
        }
    }

    /// From `FORMA_BLENDER` (preferred) or `FORMA_BLENDER_PY`.
    pub fn from_env(job_dir: impl Into<PathBuf>) -> crate::Result<Self> {
        let get = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty());
        if let Some(b) = get("FORMA_BLENDER") {
            Ok(Self::blender(b, job_dir))
        } else if let Some(p) = get("FORMA_BLENDER_PY") {
            Ok(Self::python(p, job_dir))
        } else {
            Err(WorldError::Blender(
                "set FORMA_BLENDER (a Blender binary) or FORMA_BLENDER_PY (a Python with bpy)"
                    .into(),
            ))
        }
    }

    /// The full command line (program first).
    pub fn command_line(&self) -> Vec<OsString> {
        let mut v: Vec<OsString> = vec![self.program.clone().into_os_string()];
        match self.kind {
            WorkerKind::Blender => {
                for a in [
                    "-b",
                    "--factory-startup",
                    "-Y",
                    "-q",
                    "--python-exit-code",
                    "1",
                    "--python",
                ] {
                    v.push(a.into());
                }
                v.push(self.script.clone().into_os_string());
                v.push("--".into());
            }
            WorkerKind::Python => {
                v.push("-I".into());
                v.push(self.script.clone().into_os_string());
            }
        }
        v.push("--job-dir".into());
        v.push(self.job_dir.clone().into_os_string());
        for r in &self.read_roots {
            v.push("--read-root".into());
            v.push(r.clone().into_os_string());
        }
        v
    }
}

fn default_script() -> PathBuf {
    if let Some(p) = std::env::var_os("FORMA_BRIDGE_SCRIPT").filter(|v| !v.is_empty()) {
        return PathBuf::from(p);
    }
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("blender")
        .join("forma_bridge")
        .join("worker.py")
}

#[derive(Clone, Debug, Deserialize)]
pub struct Artifact {
    pub path: String,
    pub kind: String,
    pub sha256: String,
}

#[derive(Clone, Debug, Deserialize)]
pub struct ReplyError {
    pub code: String,
    pub message: String,
    #[serde(default)]
    pub retryable: bool,
    #[serde(default)]
    pub details: Option<Value>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Reply {
    pub id: Value,
    pub ok: bool,
    #[serde(default)]
    pub data: Value,
    #[serde(default)]
    pub warnings: Vec<Value>,
    #[serde(default)]
    pub artifacts: Vec<Artifact>,
    #[serde(default)]
    pub error: Option<ReplyError>,
}

impl Reply {
    /// Warning codes, in order.
    pub fn warning_codes(&self) -> Vec<String> {
        self.warnings
            .iter()
            .filter_map(|w| w.get("code").and_then(Value::as_str).map(str::to_string))
            .collect()
    }
}

#[derive(Debug, thiserror::Error)]
pub enum CallError {
    /// The worker answered with an error.
    #[error("{cmd}: {code}: {message}")]
    Command {
        cmd: String,
        code: String,
        message: String,
        retryable: bool,
        details: Option<Value>,
    },
    /// The worker died while running `cmd`; it has been restarted.
    #[error("{cmd}: worker crashed ({status}); restarted{replayed}; stderr tail: {stderr_tail}")]
    Crashed {
        cmd: String,
        status: String,
        stderr_tail: String,
        replayed: String,
    },
    /// No answer within the timeout; the worker was killed and restarted.
    #[error("{cmd}: no reply after {after:?}; worker restarted{replayed}")]
    Timeout {
        cmd: String,
        after: Duration,
        replayed: String,
    },
    /// The worker could not be started (or restarted).
    #[error("worker failed to start: {0}")]
    Start(String),
    #[error("worker protocol error: {0}")]
    Protocol(String),
}

impl CallError {
    /// Whether sending the same command again may succeed.
    pub fn retryable(&self) -> bool {
        match self {
            CallError::Command { retryable, .. } => *retryable,
            CallError::Crashed { .. } | CallError::Timeout { .. } => true,
            CallError::Start(_) | CallError::Protocol(_) => false,
        }
    }

    /// Stable error code (`WORKER_CRASHED`, `TIMEOUT`, the worker's code, ...).
    pub fn code(&self) -> &str {
        match self {
            CallError::Command { code, .. } => code,
            CallError::Crashed { .. } => "WORKER_CRASHED",
            CallError::Timeout { .. } => "TIMEOUT",
            CallError::Start(_) => "WORKER_START_FAILED",
            CallError::Protocol(_) => "PROTOCOL",
        }
    }
}

impl From<CallError> for WorldError {
    fn from(e: CallError) -> Self {
        match &e {
            CallError::Command { code, .. } if code == "NOT_FOUND" => {
                WorldError::NotFound(e.to_string())
            }
            CallError::Command { code, .. }
                if code == "UNSUPPORTED" || code == "CONTROL_RIG_UNSUPPORTED" =>
            {
                WorldError::Unsupported(e.to_string())
            }
            _ => WorldError::Blender(e.to_string()),
        }
    }
}

struct Proc {
    child: Child,
    stdin: ChildStdin,
    lines: Receiver<String>,
    stderr: Arc<Mutex<VecDeque<String>>>,
    ready: Value,
}

impl Proc {
    fn tail(&self) -> String {
        self.stderr
            .lock()
            .map(|t| t.iter().cloned().collect::<Vec<_>>().join("\n"))
            .unwrap_or_default()
    }

    fn kill(&mut self) -> String {
        let _ = self.child.kill();
        match self.child.wait() {
            Ok(s) => s.to_string(),
            Err(e) => format!("wait failed: {e}"),
        }
    }
}

/// A running worker. Not `Sync`; one caller at a time.
pub struct Worker {
    cfg: WorkerConfig,
    proc: Option<Proc>,
    next_id: u64,
    restarts: u32,
    cold_start: Duration,
    /// Arguments of the last successful `scene.open`, replayed after a restart.
    opened: Option<Value>,
    /// Lines on stdout that were not protocol replies (Blender's own prints).
    pub noise: Vec<String>,
}

impl Worker {
    pub fn start(cfg: WorkerConfig) -> Result<Self, CallError> {
        let mut w = Self {
            cfg,
            proc: None,
            next_id: 0,
            restarts: 0,
            cold_start: Duration::ZERO,
            opened: None,
            noise: Vec::new(),
        };
        w.spawn()?;
        Ok(w)
    }

    /// Start from `FORMA_BLENDER` / `FORMA_BLENDER_PY` with `job_dir`.
    pub fn from_env(job_dir: impl Into<PathBuf>) -> crate::Result<Self> {
        Ok(Self::start(WorkerConfig::from_env(job_dir)?)?)
    }

    pub fn config(&self) -> &WorkerConfig {
        &self.cfg
    }
    /// Time from spawn to the worker's ready line (last start).
    pub fn cold_start(&self) -> Duration {
        self.cold_start
    }
    pub fn restarts(&self) -> u32 {
        self.restarts
    }
    pub fn pid(&self) -> Option<u32> {
        self.proc.as_ref().map(|p| p.child.id())
    }
    /// The worker's ready line (`worker`, `protocol`, `version`, `commands`, ...).
    pub fn ready_info(&self) -> Option<&Value> {
        self.proc.as_ref().map(|p| &p.ready)
    }
    pub fn stderr_tail(&self) -> String {
        self.proc.as_ref().map(Proc::tail).unwrap_or_default()
    }

    fn spawn(&mut self) -> Result<(), CallError> {
        std::fs::create_dir_all(&self.cfg.job_dir)
            .map_err(|e| CallError::Start(format!("job dir: {e}")))?;
        let line = self.cfg.command_line();
        let (prog, args) = line
            .split_first()
            .ok_or_else(|| CallError::Start("empty command line".into()))?;
        let mut cmd = Command::new(prog);
        cmd.args(args)
            .current_dir(&self.cfg.job_dir)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        for (k, v) in &self.cfg.env {
            cmd.env(k, v);
        }
        let t0 = Instant::now();
        let mut child = cmd
            .spawn()
            .map_err(|e| CallError::Start(format!("{}: {e}", self.cfg.program.display())))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| CallError::Start("no stdin".into()))?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| CallError::Start("no stdout".into()))?;
        let stderr_pipe = child
            .stderr
            .take()
            .ok_or_else(|| CallError::Start("no stderr".into()))?;
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                match line {
                    Ok(l) => {
                        if tx.send(l).is_err() {
                            break;
                        }
                    }
                    Err(_) => break,
                }
            }
        });
        let tail = Arc::new(Mutex::new(VecDeque::new()));
        let tail2 = Arc::clone(&tail);
        std::thread::spawn(move || {
            for line in BufReader::new(stderr_pipe).lines() {
                let Ok(l) = line else { break };
                if let Ok(mut t) = tail2.lock() {
                    if t.len() == STDERR_TAIL_LINES {
                        t.pop_front();
                    }
                    t.push_back(l);
                }
            }
        });
        let mut p = Proc {
            child,
            stdin,
            lines: rx,
            stderr: tail,
            ready: Value::Null,
        };
        let deadline = t0 + self.cfg.startup_timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match p.lines.recv_timeout(left) {
                Ok(l) => match serde_json::from_str::<Value>(&l) {
                    Ok(v) if v.get("id").and_then(Value::as_str) == Some("__ready__") => {
                        p.ready = v.get("data").cloned().unwrap_or(Value::Null);
                        break;
                    }
                    _ => self.noise.push(l),
                },
                Err(RecvTimeoutError::Timeout) => {
                    let st = p.kill();
                    return Err(CallError::Start(format!(
                        "no ready line within {:?} ({st}); stderr: {}",
                        self.cfg.startup_timeout,
                        p.tail()
                    )));
                }
                Err(RecvTimeoutError::Disconnected) => {
                    let st = p.kill();
                    return Err(CallError::Start(format!(
                        "exited before ready ({st}); stderr: {}",
                        p.tail()
                    )));
                }
            }
        }
        self.cold_start = t0.elapsed();
        self.proc = Some(p);
        Ok(())
    }

    /// Restart and replay `scene.open`. Returns a note for the error message.
    fn restart(&mut self) -> String {
        if let Some(mut p) = self.proc.take() {
            p.kill();
        }
        self.restarts += 1;
        if let Err(e) = self.spawn() {
            return format!(" FAILED: {e}");
        }
        match self.opened.clone() {
            Some(args) => match self.call_once("scene.open", &args, self.cfg.startup_timeout) {
                Ok(r) if r.ok => {
                    "; scene re-opened from disk (unsaved in-memory edits are lost)".into()
                }
                Ok(r) => format!(
                    "; scene re-open failed: {}",
                    r.error.map(|e| e.message).unwrap_or_default()
                ),
                Err(e) => format!("; scene re-open failed: {e}"),
            },
            None => String::new(),
        }
    }

    fn call_once(
        &mut self,
        cmd: &str,
        args: &Value,
        timeout: Duration,
    ) -> Result<Reply, CallError> {
        if self.proc.is_none() {
            self.spawn()?;
        }
        self.next_id += 1;
        let id = self.next_id;
        let line = json!({"id": id, "cmd": cmd, "args": args}).to_string();
        let Some(p) = self.proc.as_mut() else {
            return Err(CallError::Start("worker is not running".into()));
        };
        let sent = p
            .stdin
            .write_all(line.as_bytes())
            .and_then(|()| p.stdin.write_all(b"\n"))
            .and_then(|()| p.stdin.flush());
        let deadline = Instant::now() + timeout;
        let mut noise = Vec::new();
        let outcome = if sent.is_err() {
            Err(false)
        } else {
            loop {
                let left = deadline.saturating_duration_since(Instant::now());
                match p.lines.recv_timeout(left) {
                    Ok(l) => match serde_json::from_str::<Reply>(&l) {
                        Ok(r) if r.id.as_u64() == Some(id) => break Ok(r),
                        Ok(_) => {}
                        Err(_) => noise.push(l),
                    },
                    Err(RecvTimeoutError::Timeout) => break Err(true),
                    Err(RecvTimeoutError::Disconnected) => break Err(false),
                }
            }
        };
        self.noise.extend(noise);
        match outcome {
            Ok(r) => Ok(r),
            Err(timed_out) => {
                let (status, tail) = {
                    let st = if timed_out {
                        p.kill()
                    } else {
                        // Give the process a moment to finish exiting, then reap it.
                        let t0 = Instant::now();
                        loop {
                            match p.child.try_wait() {
                                Ok(Some(s)) => break s.to_string(),
                                Ok(None) if t0.elapsed() < Duration::from_secs(5) => {
                                    std::thread::sleep(Duration::from_millis(20));
                                }
                                _ => break p.kill(),
                            }
                        }
                    };
                    (st, p.tail())
                };
                let replayed = self.restart();
                if timed_out {
                    Err(CallError::Timeout {
                        cmd: cmd.into(),
                        after: timeout,
                        replayed,
                    })
                } else {
                    Err(CallError::Crashed {
                        cmd: cmd.into(),
                        status,
                        stderr_tail: last_chars(&tail, 2000),
                        replayed,
                    })
                }
            }
        }
    }

    /// Send a command; the reply as sent (including `ok: false` replies).
    pub fn call_raw(
        &mut self,
        cmd: &str,
        args: Value,
        timeout: Option<Duration>,
    ) -> Result<Reply, CallError> {
        let t = timeout.unwrap_or(self.cfg.call_timeout);
        let r = self.call_once(cmd, &args, t)?;
        if cmd == "scene.open" && r.ok {
            self.opened = Some(args);
        }
        Ok(r)
    }

    /// Send a command; an `ok: false` reply becomes [`CallError::Command`].
    pub fn call(&mut self, cmd: &str, args: Value) -> Result<Reply, CallError> {
        let r = self.call_raw(cmd, args, None)?;
        if r.ok {
            return Ok(r);
        }
        let e = r.error.unwrap_or(ReplyError {
            code: "UNKNOWN".into(),
            message: "error reply without details".into(),
            retryable: false,
            details: None,
        });
        Err(CallError::Command {
            cmd: cmd.into(),
            code: e.code,
            message: e.message,
            retryable: e.retryable,
            details: e.details,
        })
    }

    // -- typed helpers ------------------------------------------------------------------

    pub fn hello(&mut self) -> Result<Value, CallError> {
        Ok(self.call("bridge.hello", json!({}))?.data)
    }

    /// `sleep_s` > 0 makes the worker sleep (test hook for timeouts and crashes).
    pub fn ping(&mut self, sleep_s: f64) -> Result<Reply, CallError> {
        let args = if sleep_s > 0.0 {
            json!({"sleep_s": sleep_s})
        } else {
            json!({})
        };
        self.call("ping", args)
    }

    /// Open a `.blend` (path relative to the job dir, or absolute inside it).
    pub fn open(&mut self, blend: &str) -> Result<Value, CallError> {
        Ok(self.call("scene.open", json!({"blend": blend}))?.data)
    }

    pub fn summary(&mut self) -> Result<Value, CallError> {
        Ok(self.call("scene.summary", json!({}))?.data)
    }

    /// `scene.pull` into `out` (relative to the job dir) with extra `args` merged in
    /// (`detail`, `samples`, `cameras_per_frame`). Returns the reply.
    pub fn pull(&mut self, out: &str, extra: Value) -> Result<Reply, CallError> {
        let mut args = json!({"out": out});
        merge(&mut args, extra);
        self.call("scene.pull", args)
    }

    /// Pull and load in one step.
    pub fn pull_and_load(&mut self, out: &str, extra: Value) -> crate::Result<LoadedScene> {
        self.pull(out, extra)?;
        load_scene(&self.cfg.job_dir.join(out))
    }

    /// `motion.push` of a bake package directory (relative to the job dir). `extra`:
    /// `armatures`, `mode`, `control_rig`, `frame_offset`, `verify`, `take`.
    pub fn push_motion(&mut self, bake: &str, extra: Value) -> Result<Reply, CallError> {
        let mut args = json!({"bake": bake});
        merge(&mut args, extra);
        self.call("motion.push", args)
    }

    /// `physics.push`; `extra`: `rb_policy`, `objects`, `mode`, `frame_offset`, `verify`.
    pub fn push_physics(&mut self, bake: &str, extra: Value) -> Result<Reply, CallError> {
        let mut args = json!({"bake": bake});
        merge(&mut args, extra);
        self.call("physics.push", args)
    }

    pub fn push_events(&mut self, bake: &str) -> Result<Reply, CallError> {
        self.call("events.push", json!({"bake": bake}))
    }

    pub fn push_parts(&mut self, glb: &str) -> Result<Reply, CallError> {
        self.call("parts.push", json!({"glb": glb}))
    }

    /// `save` with `mode` `copy` or `side_library` (and optional `path`).
    pub fn save(&mut self, mode: &str, path: Option<&str>) -> Result<Reply, CallError> {
        let mut args = json!({"mode": mode});
        if let Some(p) = path {
            args["path"] = json!(p);
        }
        self.call("save", args)
    }

    pub fn revert(&mut self, push_id: &str) -> Result<Reply, CallError> {
        self.call("undo.revert", json!({"push_id": push_id}))
    }

    pub fn stamp_ids(&mut self, scope: &str) -> Result<Reply, CallError> {
        self.call("ids.stamp", json!({"scope": scope}))
    }

    /// `transform.set`: the object's new rigid `world_from_local` (metres; the object's
    /// own scale is kept). `extra`: `keep_children`, `policy` (`refuse` default,
    /// `override`, `offset`), `verify`. An animated object is refused with
    /// `ANIMATED_TRANSFORM` unless `policy` resolves it.
    pub fn set_transform(
        &mut self,
        object: &str,
        world: &crate::math::Pose,
        extra: Value,
    ) -> Result<Reply, CallError> {
        let mut args = json!({"object": object, "matrix": row_major(world)});
        merge(&mut args, extra);
        self.call("transform.set", args)
    }

    /// `transform.snapshot`: records the transform channels of `objects` and the pose
    /// channels of `armatures` (reverting it restores them exactly).
    pub fn snapshot(
        &mut self,
        objects: &[String],
        armatures: &[String],
        label: &str,
    ) -> Result<Reply, CallError> {
        self.call(
            "transform.snapshot",
            json!({"objects": objects, "armatures": armatures, "label": label}),
        )
    }

    /// `scene.frame_range` (recorded; `push_id` is null when nothing changed).
    pub fn frame_range(&mut self, start: i32, end: i32) -> Result<Reply, CallError> {
        self.call("scene.frame_range", json!({"start": start, "end": end}))
    }

    /// `undo.list`: the bridge revert log, oldest first.
    pub fn undo_list(&mut self) -> Result<Reply, CallError> {
        self.call("undo.list", json!({}))
    }

    /// `preflight.pushes`: the know-how ledger, oldest first.
    pub fn knowhow_list(&mut self) -> Result<Reply, CallError> {
        self.call("preflight.pushes", json!({}))
    }

    /// `preflight.revert` of a know-how push (fixes, camera, lighting, exposure, presets).
    pub fn knowhow_revert(&mut self, push_id: &str) -> Result<Reply, CallError> {
        self.call("preflight.revert", json!({"push_id": push_id}))
    }

    /// Ask the worker to exit and wait for it.
    pub fn shutdown(mut self) -> Result<(), CallError> {
        let r = self.call_raw("shutdown", json!({}), Some(Duration::from_secs(10)));
        if let Some(mut p) = self.proc.take() {
            let t0 = Instant::now();
            loop {
                match p.child.try_wait() {
                    Ok(Some(_)) => break,
                    Ok(None) if t0.elapsed() < Duration::from_secs(10) => {
                        std::thread::sleep(Duration::from_millis(20));
                    }
                    _ => {
                        p.kill();
                        break;
                    }
                }
            }
        }
        r.map(|_| ())
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(mut p) = self.proc.take() {
            let _ = p
                .stdin
                .write_all(b"{\"id\":0,\"cmd\":\"shutdown\",\"args\":{}}\n");
            let _ = p.stdin.flush();
            let t0 = Instant::now();
            while t0.elapsed() < Duration::from_secs(3) {
                if let Ok(Some(_)) = p.child.try_wait() {
                    return;
                }
                std::thread::sleep(Duration::from_millis(20));
            }
            p.kill();
        }
    }
}

fn last_chars(s: &str, n: usize) -> String {
    let skip = s.chars().count().saturating_sub(n);
    s.chars().skip(skip).collect()
}

/// Row-major 4×4 of a pose (translation in `m[3], m[7], m[11]`), the bridge's convention.
pub fn row_major(p: &crate::math::Pose) -> Vec<f64> {
    let m = p.to_mat4();
    let mut out = Vec::with_capacity(16);
    for r in 0..4 {
        for c in 0..4 {
            out.push(m.col(c)[r]);
        }
    }
    out
}

fn merge(base: &mut Value, extra: Value) {
    if let (Some(b), Value::Object(e)) = (base.as_object_mut(), extra) {
        for (k, v) in e {
            b.insert(k, v);
        }
    }
}
