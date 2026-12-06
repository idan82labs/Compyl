//! The `shot` tool: preflight, safe fixes, framing, lighting, shot check, proofs and finals.
//!
//! `shot preflight` · `shot fix` · `shot fix(COLOR_VIEW_STANDARD)` · `shot frame(hero, medium)`
//! · `shot light(three_point)` · `shot check` · `shot render(proof)` ·
//! `shot render(final, frames=1-48)` · `shot status`; several in one call run in order.
//! `renderer=auto|engine|blender` picks who renders proofs, previews and finals (default
//! `auto`: the engine renderer when one is registered and the frame needs no approximation
//! that would change the picture, Blender otherwise; every reply says which ran and why).
//!
//! Every command maps onto a know-how worker command (`docs/world/knowhow.md`). Changes are
//! know-how pushes, listed by `tx list` and reverted by `tx revert`.
//!
//! Renderer seam: [`Renderer`] is what renders a proof or final frames. Blender is built in;
//! another binary can register the engine renderer with [`set_engine_renderer`]. Until one
//! is registered, `renderer=engine` answers `NOT_AVAILABLE`.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use serde_json::{json, Value};

/// CONTRACT CHANGE (studio): the surface error type, so another crate's [`Renderer`] can
/// return a coded error (`ShotError::new("CODE", "message")`).
pub use super::common::Err as ShotError;
use super::common::{put_err, Err, R};
use super::names;
use super::reply::{n, Answer, Line, Out};
use super::session::{PushRec, Session};
use crate::ingest::Ingested;
use crate::types::{Provenance, Severity};

const EXAMPLE: &str = "shot frame(hero, medium) light(three_point) render(proof)";
const PROOF_DIR: &str = "renders/proof";
const FINAL_DIR: &str = "renders/final";
/// Seconds between progress checkpoints of a final render (the job file is updated per frame).
pub const FINAL_BUDGET_S: f64 = 60.0;

// ------------------------------------------------------------------------------- seam

/// What a proof render needs.
#[derive(Clone, Debug)]
pub struct ProofRequest {
    /// CONTRACT CHANGE (studio): `true` for `render(preview)`: one frame at up to 640 px
    /// wide and preview quality instead of a 320 px proof sheet.
    pub preview: bool,
    /// `auto` or a frame spec (`1-48`, `1,12,24`).
    pub frames: String,
    /// Subject object (armature or mesh) name; `None` = the renderer's guess.
    pub subject: Option<String>,
    /// Apply the suggested exposure to the scene (recorded, revertible).
    pub apply_exposure: bool,
    /// Output directory, relative to the session directory.
    pub out: String,
}

/// Proof metrics, as numbers.
#[derive(Clone, Debug, Default)]
pub struct ProofMetrics {
    /// Minimum subject hull coverage of the frame over the proof frames.
    pub coverage: Option<f64>,
    /// Maximum occluded fraction of the subject.
    pub occluded: Option<f64>,
    /// Maximum share of clipped pixels, percent.
    pub clipped_pct: Option<f64>,
    /// Subject log-average luminance after exposure (0.18 = middle grey).
    pub subject_key: Option<f64>,
    /// Suggested exposure, EV.
    pub ev_suggest: Option<f64>,
    pub black_frames: Vec<i64>,
}

/// CONTRACT CHANGE (studio): how a render ran, stated in every reply: renderer, engine,
/// backend (CPU / GPU / GPU ray query), samples, time and what was approximated.
#[derive(Clone, Debug, Default)]
pub struct RunInfo {
    /// `engine` or `blender`.
    pub renderer: String,
    /// What rendered inside it (`forma-render`, `CYCLES`, `BLENDER_EEVEE`, …).
    pub engine: String,
    /// `CPU`, `GPU`, `GPU ray query`, or Blender's device name.
    pub backend: String,
    pub spp: Option<u32>,
    pub denoiser: Option<String>,
    /// Wall seconds of the render(s).
    pub seconds: Option<f64>,
    /// What this render approximated, one short item each (empty = nothing).
    pub approximations: Vec<String>,
}

impl RunInfo {
    /// `engine CPU 4spp+oidn 1.9s` / `blender CYCLES CPU 16spp 6.2s`.
    pub fn summary(&self) -> String {
        let mut t = self.renderer.clone();
        if !self.engine.is_empty() && self.renderer != "engine" {
            t.push(' ');
            t.push_str(&self.engine);
        }
        if !self.backend.is_empty() {
            t.push(' ');
            t.push_str(&self.backend);
        }
        if let Some(spp) = self.spp {
            t.push_str(&format!(" {spp}spp"));
            if let Some(d) = self.denoiser.as_deref().filter(|d| *d != "none") {
                t.push_str(&format!("+{d}"));
            }
        }
        if let Some(sec) = self.seconds {
            t.push_str(&format!(" {}s", n(sec, 1)));
        }
        t
    }
}

/// CONTRACT CHANGE (studio): what a renderer would approximate for the current scene.
#[derive(Clone, Debug, Default)]
pub struct Fidelity {
    /// Approximations that change the picture (estimated materials, unsupported lights,
    /// volumes, hair, …), one short numeric item each. Non-empty: `auto` finals go to Blender.
    pub changes_picture: Vec<String>,
    /// Approximations that do not change the picture, stated for the record.
    pub notes: Vec<String>,
}

/// A proof: contact sheet, frames, metrics, and the exposure change if one was applied.
#[derive(Clone, Debug, Default)]
pub struct ProofResult {
    /// CONTRACT CHANGE (studio): how it ran.
    pub run: RunInfo,
    /// CONTRACT CHANGE (studio): extra answer lines from the renderer (passes, coverage).
    pub extra: Vec<String>,
    pub contact_sheet: Option<PathBuf>,
    pub images: Vec<PathBuf>,
    pub metrics: ProofMetrics,
    /// (old, new) exposure when applied.
    pub exposure: Option<(f64, f64)>,
    /// Change-list id of the applied exposure.
    pub push_id: Option<String>,
    /// Full renderer reply.
    pub raw: Value,
}

/// CONTRACT CHANGE (studio): label passes of `render(labels)`: object ID, depth and normal
/// from one primary ray per pixel (no path tracing).
#[derive(Clone, Debug, Default)]
pub struct LabelResult {
    pub run: RunInfo,
    /// Answer lines after the first (one per frame: files, subject share, depth range).
    pub lines: Vec<String>,
    pub images: Vec<PathBuf>,
    pub raw: Value,
}

/// A final-render request (resumable: existing frames are kept).
#[derive(Clone, Debug)]
pub struct FinalRequest {
    pub frames: String,
    pub preset: String,
    pub container: String,
    pub out: String,
    pub budget_s: f64,
}

#[derive(Clone, Debug)]
pub enum RenderError {
    /// The renderer cannot do this here; one line why.
    NotAvailable(String),
    Failed(Err),
}

impl From<Err> for RenderError {
    fn from(e: Err) -> Self {
        RenderError::Failed(e)
    }
}

/// Renders proofs and finals for `shot`.
pub trait Renderer: Send + Sync {
    fn name(&self) -> &'static str;
    fn proof(&self, s: &mut Session, req: &ProofRequest) -> Result<ProofResult, RenderError>;

    /// CONTRACT CHANGE (studio): label passes for `req.frames` (first frame) into `req.out`.
    fn labels(&self, _s: &mut Session, _req: &ProofRequest) -> Result<LabelResult, RenderError> {
        Err(RenderError::NotAvailable(format!(
            "render(labels) needs the engine renderer (forma-studio); {} has no label passes",
            self.name()
        )))
    }
    /// CONTRACT CHANGE (studio): what this renderer would approximate for the session's
    /// scene. The default (Blender itself) approximates nothing.
    fn fidelity(&self, _s: &mut Session) -> Result<Fidelity, RenderError> {
        Ok(Fidelity::default())
    }
    /// Final frames; returns the job status JSON (`state`, `frames_done`, `frames_total`, …).
    fn render_final(&self, _s: &mut Session, _req: &FinalRequest) -> Result<Value, RenderError> {
        Err(RenderError::NotAvailable(format!(
            "the {} renderer does not render finals",
            self.name()
        )))
    }
}

static ENGINE: OnceLock<Box<dyn Renderer>> = OnceLock::new();
/// CONTRACT CHANGE (studio): the executable that runs `__render-final` in the background
/// (set by [`crate::cli::run`], so any binary built on the CLI qualifies).
static BACKGROUND_EXE: OnceLock<PathBuf> = OnceLock::new();

/// CONTRACT CHANGE (studio): registers the executable that runs background finals.
pub fn set_background_exe(p: PathBuf) {
    let _ = BACKGROUND_EXE.set(p);
}

/// The executable that runs background jobs (`__render-final`), if any.
pub fn background_exe() -> Option<PathBuf> {
    std::env::var_os("FORMA_WORLD_BIN")
        .map(PathBuf::from)
        .or_else(|| BACKGROUND_EXE.get().cloned())
        .or_else(|| {
            std::env::current_exe()
                .ok()
                .filter(|p| p.file_stem().is_some_and(|x| x == "forma-world"))
        })
}

/// Whether an engine renderer is registered in this process.
pub fn engine_registered() -> bool {
    ENGINE.get().is_some()
}

/// Registers the engine renderer (once per process). Returns it back if one is already set.
pub fn set_engine_renderer(r: Box<dyn Renderer>) -> Result<(), Box<dyn Renderer>> {
    ENGINE.set(r)
}

/// Blender through the know-how worker commands.
pub struct BlenderRenderer;

fn f(v: &Value) -> Option<f64> {
    v.as_f64()
}

impl Renderer for BlenderRenderer {
    fn name(&self) -> &'static str {
        "blender"
    }

    fn proof(&self, s: &mut Session, req: &ProofRequest) -> Result<ProofResult, RenderError> {
        let mut args = json!({"frames": req.frames, "out": req.out,
                              "apply_exposure": req.apply_exposure, "seed": 0});
        if req.preview {
            args["width"] = json!(640);
            args["samples"] = json!(PREVIEW_SAMPLES);
            args["tag"] = json!("preview");
        }
        if let Some(sub) = &req.subject {
            args["subject"] = json!(sub);
        }
        let w = s.worker().map_err(Err::from)?;
        let r = w.call("render.proof", args).map_err(Err::from)?;
        let d = r.data;
        let m = &d["metrics"];
        let applied = &d["exposure_applied"];
        let engine = d["engine"].as_str().unwrap_or("?").to_string();
        let run = RunInfo {
            renderer: "blender".into(),
            backend: d["device_used"]["device"]
                .as_str()
                .unwrap_or("?")
                .to_string(),
            spp: (engine == "CYCLES").then_some(if req.preview { PREVIEW_SAMPLES } else { 16 }),
            denoiser: None,
            seconds: d["seconds_total"].as_f64(),
            approximations: Vec::new(),
            engine,
        };
        Ok(ProofResult {
            run,
            extra: Vec::new(),
            contact_sheet: d["contact_sheet"].as_str().map(PathBuf::from),
            images: d["images"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str().map(PathBuf::from))
                .collect(),
            metrics: ProofMetrics {
                coverage: f(&m["subject_coverage"]),
                occluded: f(&m["subject_occluded"]),
                clipped_pct: f(&m["clipped_pct"]),
                subject_key: f(&m["subject_key"]),
                ev_suggest: f(&m["exposure_ev_suggest"]),
                black_frames: m["black_frames"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_i64)
                    .collect(),
            },
            exposure: f(&applied["old"]).zip(f(&applied["new"])),
            push_id: applied["push_id"].as_str().map(str::to_string),
            raw: d,
        })
    }

    /// Starts the final render in the background (a detached `forma-world` process with its
    /// own worker on a snapshot of the working copy) and returns at once; `shot status`
    /// reads its progress. Without a `forma-world` executable (library use, tests) it renders
    /// in this process, blocking.
    fn render_final(&self, s: &mut Session, req: &FinalRequest) -> Result<Value, RenderError> {
        if let Some(pid) = running_job(&s.dir) {
            return Ok(json!({"state": "running", "pid": pid, "background": true}));
        }
        s.save_work().map_err(Err::from)?;
        let dir = s.dir.clone();
        std::fs::create_dir_all(dir.join("renders")).map_err(|e| Err::new("IO", e.to_string()))?;
        std::fs::copy(dir.join(super::session::WORK_BLEND), dir.join(FINAL_SRC))
            .map_err(|e| Err::new("IO", format!("snapshot for the final: {e}")))?;
        let Some(exe) = background_exe() else {
            let d = run_final_job(&dir, req).map_err(Err::from)?;
            return Ok(d);
        };
        let log = std::fs::File::create(dir.join(FINAL_LOG))
            .map_err(|e| Err::new("IO", e.to_string()))?;
        let log2 = log.try_clone().map_err(|e| Err::new("IO", e.to_string()))?;
        let child = std::process::Command::new(exe)
            .arg("__render-final")
            .arg(&dir)
            .arg(&req.frames)
            .arg(&req.preset)
            .arg(&req.container)
            .stdin(std::process::Stdio::null())
            .stdout(log)
            .stderr(log2)
            .spawn()
            .map_err(|e| Err::new("IO", format!("start the final render: {e}")))?;
        let _ = std::fs::write(dir.join(FINAL_LOCK), child.id().to_string());
        Ok(json!({"state": "started", "background": true, "pid": child.id(), "log": FINAL_LOG}))
    }
}

/// CONTRACT CHANGE (studio): shared with the engine renderer's background final.
pub const FINAL_SRC: &str = "renders/final_src.blend";
pub const FINAL_LOG: &str = "renders/final.log";
pub const FINAL_LOCK: &str = "renders/final.lock";
pub const FINAL_OUT: &str = FINAL_DIR;
pub const PREVIEW_DIR: &str = "renders/preview";
pub const LABELS_DIR: &str = "renders/labels";
/// Cycles samples of a Blender `render(preview)`.
pub const PREVIEW_SAMPLES: u32 = 64;

/// The pid of a running background final, if any.
/// CONTRACT CHANGE (studio): public for the engine renderer.
pub fn running_job(dir: &std::path::Path) -> Option<u32> {
    let pid: u32 = std::fs::read_to_string(dir.join(FINAL_LOCK))
        .ok()?
        .trim()
        .parse()
        .ok()?;
    let proc_root = std::path::Path::new("/proc");
    if proc_root.is_dir() && !proc_root.join(pid.to_string()).exists() {
        let _ = std::fs::remove_file(dir.join(FINAL_LOCK));
        return None;
    }
    Some(pid)
}

/// Runs a final render to the end with its own worker on `renders/final_src.blend` (the
/// background half of `shot render(final)`; `forma-world __render-final` calls it).
pub fn run_final_job(dir: &std::path::Path, req: &FinalRequest) -> crate::Result<Value> {
    let mut w = crate::bridge::Worker::from_env(dir)?;
    w.open(FINAL_SRC)?;
    let r = loop {
        let r = w.call_raw(
            "render.final",
            json!({"frames": req.frames, "preset": req.preset, "container": req.container,
                   "out": req.out, "budget_s": req.budget_s}),
            Some(std::time::Duration::from_secs(24 * 3600)),
        )?;
        if !r.ok {
            let e = r.error.map_or("render.final failed".to_string(), |e| {
                format!("{}: {}", e.code, e.message)
            });
            return Err(crate::WorldError::Blender(e));
        }
        if r.data["state"].as_str() != Some("paused") {
            break r.data;
        }
    };
    let _ = w.shutdown();
    Ok(r)
}

/// Progress of the final render (read from its job file; no worker needed).
fn final_status(dir: &std::path::Path) -> R<Value> {
    let running = running_job(dir);
    let job = std::fs::read(dir.join(FINAL_DIR).join("forma_job.json"))
        .ok()
        .and_then(|b| serde_json::from_slice::<Value>(&b).ok());
    match (job, running) {
        (Some(mut j), r) => {
            if r.is_some() {
                j["state"] = json!("running");
            }
            Ok(j)
        }
        (None, Some(pid)) => Ok(json!({"state": "starting", "pid": pid})),
        (None, None) => Err(Err::new(
            "UNKNOWN_JOB",
            "no final render in this session; shot render(final, frames=1-48)",
        )),
    }
}

/// Who renders (CONTRACT CHANGE (studio): `auto`, the default, and `cycles` = `blender`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Choice {
    Auto,
    Engine,
    Blender,
}

const RENDERERS: [&str; 4] = ["auto", "engine", "blender", "cycles"];

fn choice(which: &str) -> Result<Choice, Err> {
    match which {
        "auto" => Ok(Choice::Auto),
        "blender" | "cycles" => Ok(Choice::Blender),
        "engine" => match ENGINE.get() {
            Some(_) => Ok(Choice::Engine),
            None => Err(Err::new(
                "NOT_AVAILABLE",
                "the engine renderer is not in this build; renderer=blender renders with Blender",
            )),
        },
        other => Err(Err::new(
            "BAD_ARG",
            format!(
                "renderer={other}{}; renderers: auto, engine, blender",
                names::hint(other, RENDERERS)
            ),
        )),
    }
}

fn blender_renderer() -> &'static dyn Renderer {
    static BLENDER: BlenderRenderer = BlenderRenderer;
    &BLENDER
}

fn engine_renderer() -> Option<&'static dyn Renderer> {
    ENGINE.get().map(|b| b.as_ref())
}

// ------------------------------------------------------------------------------- parsing

#[derive(Clone, Debug, PartialEq)]
struct Cmd {
    name: String,
    pos: Vec<String>,
    kw: Vec<(String, String)>,
}

impl Cmd {
    fn kw(&self, k: &str) -> Option<&str> {
        self.kw
            .iter()
            .find(|(a, _)| a == k)
            .map(|(_, v)| v.as_str())
    }
}

/// `name`, `name(a, b, k=v)` and `key=value` options, separated by spaces or `;`.
/// Commands and `key=value` options.
type Parsed = (Vec<Cmd>, Vec<(String, String)>);

fn parse(text: &str) -> R<Parsed> {
    let bad = |m: String| Err::new("PARSE", format!("{m}; example: shot {EXAMPLE}"));
    let ch: Vec<char> = text.chars().collect();
    let mut i = 0;
    let mut cmds = Vec::new();
    let mut opts = Vec::new();
    while i < ch.len() {
        if ch[i].is_whitespace() || ch[i] == ';' {
            i += 1;
            continue;
        }
        let st = i;
        while i < ch.len() && (ch[i].is_alphanumeric() || "_.-".contains(ch[i])) {
            i += 1;
        }
        if st == i {
            return Err(bad(format!("unexpected '{}' at col {}", ch[i], i + 1)));
        }
        let name: String = ch[st..i].iter().collect();
        if i < ch.len() && ch[i] == '=' {
            i += 1;
            let vs = i;
            while i < ch.len() && !ch[i].is_whitespace() && ch[i] != ';' {
                i += 1;
            }
            opts.push((name.to_ascii_lowercase(), ch[vs..i].iter().collect()));
            continue;
        }
        let mut c = Cmd {
            name: name.to_ascii_lowercase(),
            pos: Vec::new(),
            kw: Vec::new(),
        };
        if i < ch.len() && ch[i] == '(' {
            let Some(close) = ch[i..].iter().position(|&x| x == ')').map(|p| p + i) else {
                return Err(bad(format!("missing ')' after '{name}('")));
            };
            let inner: String = ch[i + 1..close].iter().collect();
            for a in inner.split(',').map(str::trim).filter(|a| !a.is_empty()) {
                match a.split_once('=') {
                    Some((k, v)) => {
                        c.kw.push((k.trim().to_ascii_lowercase(), unquote(v.trim())))
                    }
                    None => c.pos.push(unquote(a)),
                }
            }
            i = close + 1;
        }
        cmds.push(c);
    }
    if cmds.is_empty() {
        return Err(bad("no command".into()));
    }
    Ok((cmds, opts))
}

fn unquote(s: &str) -> String {
    s.strip_prefix('"')
        .and_then(|x| x.strip_suffix('"'))
        .unwrap_or(s)
        .to_string()
}

const COMMANDS: [&str; 7] = [
    "preflight",
    "fix",
    "frame",
    "light",
    "check",
    "render",
    "status",
];

// ------------------------------------------------------------------------------- run

/// Checks the syntax of a `shot` text without a session (used by the SPEC test).
pub fn check_syntax(text: &str) -> Result<(), String> {
    let (cmds, opts) = parse(text).map_err(|e| e.lines.join(" "))?;
    for c in &cmds {
        if !COMMANDS.contains(&c.name.as_str()) {
            return Err(format!("unknown shot command {}", c.name));
        }
    }
    for (k, v) in &opts {
        if k != "renderer" || !RENDERERS.contains(&v.as_str()) {
            return Err(format!("unknown option {k}={v}"));
        }
    }
    Ok(())
}

pub fn run(s: &mut Session, text: &str) -> Out {
    // CONTRACT CHANGE (model): kernel-built models preview in-process and render finals in
    // Cycles through the fixed model.build / model.render bridge commands.
    if crate::model::surface::is_model(s) {
        return crate::model::surface::shot(s, text);
    }
    let mut out = Out::new("shot");
    out.more_findings = "shot preflight".into();
    let r = (|| -> R<()> {
        let (cmds, opts) = parse(text)?;
        let mut which = "auto".to_string();
        let mut explicit = false;
        for (k, v) in &opts {
            match k.as_str() {
                "renderer" => {
                    which = v.to_ascii_lowercase();
                    explicit = true;
                }
                other => {
                    return Err(Err::new(
                        "BAD_ARG",
                        format!("unknown option '{other}'; options: renderer=auto|engine|blender"),
                    ))
                }
            }
        }
        for c in &cmds {
            if !COMMANDS.contains(&c.name.as_str()) {
                return Err(Err::new(
                    "PARSE",
                    format!(
                        "unknown shot command '{}'{}; commands: preflight fix frame light check render status",
                        c.name,
                        names::hint(&c.name, COMMANDS.iter().copied())
                    ),
                ));
            }
        }
        let rd = choice(&which)?;
        if (rd == Choice::Engine || (explicit && rd == Choice::Auto))
            && !cmds.iter().any(|c| c.name == "render")
        {
            return Err(Err::new("BAD_ARG", "renderer= applies to render(...) only"));
        }
        if cmds.iter().all(|c| c.name == "status") {
            // Progress is read from the job file: no Blender, no ingest.
            return status(s, &mut out);
        }
        needs_blend(s)?;
        let ing = s.ingested().map_err(Err::from)?;
        for c in &cmds {
            match c.name.as_str() {
                "preflight" => preflight(s, &ing, c, &mut out)?,
                "fix" => fix(s, &ing, c, &mut out)?,
                "frame" => frame(s, &ing, c, &mut out)?,
                "light" => light(s, &ing, c, &mut out)?,
                "check" => check(s, &ing, c, &mut out)?,
                "render" => render(s, &ing, c, rd, &mut out)?,
                "status" => status(s, &mut out)?,
                _ => {}
            }
        }
        Ok(())
    })();
    out.header = format!("SHOT r{}", s.state.revision);
    if let Err(e) = r {
        put_err(&mut out, e);
    }
    out
}

fn needs_blend(s: &Session) -> R<()> {
    match s.state.source.as_ref().map(|x| x.kind.as_str()) {
        Some("blend") => {}
        Some(k) => {
            return Err(Err::new(
                "NOT_AVAILABLE",
                format!("shot works on .blend scenes; this session opened a {k}"),
            ))
        }
        None => {
            return Err(Err::new(
                "NO_SCENE",
                "no scene open; world open <file.blend>",
            ))
        }
    }
    if !s.blender_available() {
        return Err(Err::new(
            "NO_BLENDER",
            "Blender is not available (set FORMA_BLENDER or FORMA_BLENDER_PY)",
        ));
    }
    Ok(())
}

/// Object name of a subject the agent named (character or body), or the default subject.
fn subject(ing: &Ingested, name: Option<&str>) -> R<Option<String>> {
    let Some(n) = name else {
        return Ok(ing.chars.first().map(|c| c.name.clone()));
    };
    if ing.char_info(n).is_some() {
        return Ok(Some(n.to_string()));
    }
    if let Some(i) = ing.body_index(n) {
        return Ok(Some(ing.bodies[i].object.clone()));
    }
    let all: Vec<&str> = ing
        .chars
        .iter()
        .map(|c| c.name.as_str())
        .chain(ing.world.bodies.iter().map(|b| b.name.as_str()))
        .collect();
    Err(Err::new(
        "UNKNOWN_NAME",
        format!(
            "no character or body named '{n}'{}",
            names::hint(n, all.iter().copied())
        ),
    ))
}

fn worker_call(s: &mut Session, cmd: &str, args: Value) -> R<crate::bridge::Reply> {
    Ok(s.worker()?.call(cmd, args)?)
}

/// Records a know-how push in the change list and saves the working copy.
fn record(s: &mut Session, id: Option<&str>, what: String, out: &mut Out) -> R<()> {
    s.save_work()?;
    let Some(id) = id else { return Ok(()) };
    let rev = s.state.revision;
    s.bump();
    s.record_push(PushRec {
        id: id.to_string(),
        seq: 0,
        tool: "shot".into(),
        what,
        revision: rev,
        parts: vec![("knowhow".into(), id.to_string())],
    });
    out.pushes.push(id.to_string());
    Ok(())
}

/// A camera or lighting push that replaced an earlier one reverted it: forget that record.
fn forget_replaced(s: &mut Session, data: &Value) {
    if let Some(old) = data["replaced"].as_str() {
        s.state
            .pushes
            .retain(|r| !r.parts.iter().any(|(_, p)| p == old));
    }
}

fn sev(s: &str) -> Severity {
    match s {
        "error" => Severity::Fail,
        "warn" => Severity::Warn,
        _ => Severity::Pass,
    }
}

fn issue_line(
    code: &str,
    severity: Severity,
    subject: &str,
    msg: String,
    fix: Option<String>,
) -> Line {
    Line {
        sev: severity,
        code: code.into(),
        subject: subject.into(),
        message: msg,
        fix,
        how: Provenance::Exact,
        value: 0.0,
        limit: 0.0,
        unit: String::new(),
    }
}

fn preset_of(c: &Cmd) -> R<&'static str> {
    Ok(match c.pos.first().map(String::as_str) {
        None | Some("proof") => "proof",
        Some("preview") => "preview",
        Some("final") | Some("final_cycles") => "final_cycles",
        Some("final_eevee") => "final_eevee",
        Some(o) => {
            return Err(Err::new(
                "BAD_ARG",
                format!("preflight preset '{o}'; presets: proof preview final final_eevee"),
            ))
        }
    })
}

/// The literal command that fixes a preflight issue.
fn fix_cmd(iss: &Value, subj: Option<&str>) -> Option<String> {
    let fid = iss["fix_id"].as_str()?;
    let subj = subj.unwrap_or("<subject>");
    Some(match fid {
        "camera.push" => format!("shot frame({subj}, medium)"),
        "lighting.apply" => format!(
            "shot light({})",
            iss["fix_args"]["rig"].as_str().unwrap_or("studio_soft")
        ),
        f if f.contains('.') => return None,
        _ if iss["safe"].as_bool() == Some(true) => "shot fix".to_string(),
        f => format!("shot fix({f})"),
    })
}

fn preflight(s: &mut Session, ing: &Ingested, c: &Cmd, out: &mut Out) -> R<()> {
    let preset = preset_of(c)?;
    let sub = subject(ing, c.kw("subject"))?;
    let mut args = json!({"preset": preset});
    if let Some(x) = &sub {
        args["subject"] = json!(x);
    }
    let d = worker_call(s, "preflight.run", args)?.data;
    let issues = d["issues"].as_array().cloned().unwrap_or_default();
    let mut info = 0;
    for iss in &issues {
        let sv = sev(iss["severity"].as_str().unwrap_or("info"));
        if sv == Severity::Pass {
            info += 1;
            continue;
        }
        let fix = fix_cmd(iss, sub.as_deref());
        out.findings.push(issue_line(
            iss["id"].as_str().unwrap_or("?"),
            sv,
            iss["subject"].as_str().unwrap_or(""),
            iss["msg"].as_str().unwrap_or("").to_string(),
            fix,
        ));
    }
    let nsafe = d["n_safe_fixes"].as_u64().unwrap_or(0);
    out.answer(Answer::one(
        format!(
            "preflight {preset}: {} issue(s), {nsafe} safe fix(es){}, score {}",
            issues.len(),
            if info > 0 {
                format!(", {info} info")
            } else {
                String::new()
            },
            d["score"].as_f64().map_or("?".into(), |x| n(x, 2))
        ),
        json!({"preflight": d}),
    ));
    Ok(())
}

fn fix(s: &mut Session, ing: &Ingested, c: &Cmd, out: &mut Out) -> R<()> {
    let sub = subject(ing, c.kw("subject"))?;
    let ids: Value = if c.pos.is_empty() {
        json!("all_safe")
    } else {
        json!(c.pos)
    };
    let mut args = json!({"fix_ids": ids, "preset": preset_of(&Cmd { pos: vec![], ..c.clone() })?});
    if let Some(p) = c.kw("preset") {
        args["preset"] = json!(preset_of(&Cmd {
            pos: vec![p.to_string()],
            ..c.clone()
        })?);
    }
    if let Some(x) = &sub {
        args["subject"] = json!(x);
    }
    let d = worker_call(s, "preflight.fix", args.clone())?.data;
    let mut lines = Vec::new();
    for a in d["applied"].as_array().into_iter().flatten() {
        let ch: Vec<String> = a["changes"]
            .as_array()
            .into_iter()
            .flatten()
            .take(3)
            .map(|x| {
                format!(
                    "{} {} -> {}",
                    x["what"].as_str().unwrap_or("?"),
                    short(&x["old"]),
                    short(&x["new"])
                )
            })
            .collect();
        lines.push(format!(
            "fixed {}: {}",
            a["fix_id"].as_str().unwrap_or("?"),
            ch.join("; ")
        ));
    }
    for fl in d["failed"].as_array().into_iter().flatten() {
        let fid = fl["fix_id"].as_str().unwrap_or("?");
        let cmd = fix_cmd(&json!({"fix_id": fid}), sub.as_deref());
        out.findings.push(issue_line(
            fl["code"].as_str().unwrap_or("NOT_FIXED"),
            Severity::Warn,
            fid,
            fl["msg"].as_str().unwrap_or("not fixed").to_string(),
            cmd,
        ));
    }
    // Consent fixes still open: listed with the command that accepts them.
    if c.pos.is_empty() {
        let mut pa = json!({"preset": args["preset"]});
        if let Some(x) = &sub {
            pa["subject"] = json!(x);
        }
        let after = worker_call(s, "preflight.run", pa)?.data;
        for iss in after["issues"].as_array().into_iter().flatten() {
            let (Some(fid), Some(false)) = (iss["fix_id"].as_str(), iss["safe"].as_bool()) else {
                continue;
            };
            if fid.contains('.') {
                continue;
            }
            out.findings.push(issue_line(
                iss["id"].as_str().unwrap_or("?"),
                Severity::Warn,
                iss["subject"].as_str().unwrap_or(""),
                format!("needs your consent: {}", iss["msg"].as_str().unwrap_or("")),
                Some(format!("shot fix({fid})")),
            ));
        }
    }
    let id = d["push_id"].as_str().map(str::to_string);
    let n_applied = d["applied"].as_array().map_or(0, Vec::len);
    if n_applied == 0 {
        lines.push("nothing to fix".into());
    } else if let Some(i) = &id {
        lines.push(format!("push {i}"));
    }
    out.answer(Answer {
        lines,
        json: json!({"fix": d}),
        more: None,
    });
    if n_applied > 0 {
        let what = format!(
            "fix {}",
            d["applied"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|a| a["fix_id"].as_str())
                .collect::<Vec<_>>()
                .join(",")
        );
        record(s, id.as_deref(), what, out)?;
    }
    Ok(())
}

fn short(v: &Value) -> String {
    let t = match v {
        Value::String(s) => s.clone(),
        Value::Number(x) => x.as_f64().map_or(x.to_string(), |f| n(f, 3)),
        other => other.to_string(),
    };
    if t.chars().count() > 24 {
        format!("{}…", t.chars().take(23).collect::<String>())
    } else {
        t
    }
}

const SIZES: [&str; 5] = ["wide", "full", "medium", "close", "ecu"];
const ANGLES: [&str; 3] = ["eye", "low", "high"];

fn frame(s: &mut Session, ing: &Ingested, c: &Cmd, out: &mut Out) -> R<()> {
    let sub = subject(ing, c.pos.first().map(String::as_str))?;
    let size = c.pos.get(1).map_or("medium", String::as_str);
    if !SIZES.contains(&size) {
        return Err(Err::new(
            "BAD_ARG",
            format!(
                "shot size '{size}'{}; sizes: wide full medium close ecu",
                names::hint(size, SIZES)
            ),
        ));
    }
    let angle = c.pos.get(2).map_or("eye", String::as_str);
    let angle_v: Value = if ANGLES.contains(&angle) {
        json!(angle)
    } else if let Ok(d) = angle.parse::<f64>() {
        json!(d)
    } else {
        return Err(Err::new(
            "BAD_ARG",
            format!("angle '{angle}'; angles: eye low high or degrees"),
        ));
    };
    let mut shot = json!({"size": size, "angle": angle_v});
    if let Some(x) = &sub {
        shot["subject"] = json!(x);
    }
    if let Some(side) = c.kw("side") {
        shot["side"] = json!(side);
    }
    let d = worker_call(s, "camera.push", json!({"shot": shot}))?.data;
    forget_replaced(s, &d);
    let fr = &d["framing"];
    for iss in fr["issues"].as_array().into_iter().flatten() {
        let (code, msg) = match iss {
            Value::String(t) => (t.clone(), t.to_lowercase().replace('_', " ")),
            o => (
                o["id"].as_str().unwrap_or("FRAMING").to_string(),
                o["msg"].as_str().unwrap_or("").to_string(),
            ),
        };
        out.findings.push(issue_line(
            &code,
            Severity::Warn,
            d["camera"].as_str().unwrap_or(""),
            msg,
            None,
        ));
    }
    out.answer(Answer::one(
        format!(
            "frame {} {size} {angle}: {} lens {}mm at {} m{}, coverage {}, in frame {}%{}",
            sub.as_deref().unwrap_or("?"),
            d["camera"].as_str().unwrap_or("?"),
            d["lens_mm"].as_f64().map_or("?".into(), |x| n(x, 0)),
            d["distance_m"].as_f64().map_or("?".into(), |x| n(x, 2)),
            if d["tracking"].as_bool() == Some(true) {
                " tracking"
            } else {
                ""
            },
            fr["coverage"].as_f64().map_or("?".into(), |x| n(x, 2)),
            fr["in_frame_min"]
                .as_f64()
                .map_or("?".into(), |x| n(100.0 * x, 0)),
            fr["occluded"]
                .as_f64()
                .filter(|x| *x > 0.0)
                .map_or(String::new(), |x| format!(
                    ", occluded {}%",
                    n(100.0 * x, 0)
                ))
        ),
        json!({"camera": d}),
    ));
    let id = d["push_id"].as_str().map(str::to_string);
    record(
        s,
        id.as_deref(),
        format!("frame {} {size} {angle}", sub.as_deref().unwrap_or("?")),
        out,
    )
}

const RIGS: [&str; 4] = ["three_point", "studio_soft", "overcast", "keep"];

fn light(s: &mut Session, ing: &Ingested, c: &Cmd, out: &mut Out) -> R<()> {
    let rig = c.pos.first().map_or("three_point", String::as_str);
    if !RIGS.contains(&rig) {
        return Err(Err::new(
            "BAD_ARG",
            format!(
                "light rig '{rig}'{}; rigs: three_point studio_soft overcast keep",
                names::hint(rig, RIGS)
            ),
        ));
    }
    let sub = subject(ing, c.kw("subject").or(c.pos.get(1).map(String::as_str)))?;
    let mut args = json!({"rig": rig});
    if let Some(x) = &sub {
        args["subject"] = json!(x);
    }
    if c.kw("user_lights") == Some("hide") {
        args["user_lights"] = json!("hide");
    }
    let d = worker_call(s, "lighting.apply", args)?.data;
    forget_replaced(s, &d);
    let lights = d["lights"].as_array().map_or(0, Vec::len);
    out.answer(Answer::one(
        format!(
            "light {rig}: {lights} light(s){}",
            d["hidden_user_lights"]
                .as_array()
                .filter(|v| !v.is_empty())
                .map_or(String::new(), |v| format!(
                    ", {} user light(s) hidden",
                    v.len()
                ))
        ),
        json!({"lighting": d}),
    ));
    let id = d["push_id"].as_str().map(str::to_string);
    record(s, id.as_deref(), format!("light {rig}"), out)
}

fn check(s: &mut Session, ing: &Ingested, c: &Cmd, out: &mut Out) -> R<()> {
    let sub = subject(ing, c.pos.first().map(String::as_str).or(c.kw("subject")))?;
    let mut args = json!({});
    if let Some(x) = &sub {
        args["subject"] = json!(x);
    }
    if let Some(fr) = c.kw("frames") {
        args["frames"] = json!(fr);
    }
    let d = worker_call(s, "shot.check", args)?.data;
    for iss in d["issues"].as_array().into_iter().flatten() {
        let sv = sev(iss["severity"].as_str().unwrap_or("info"));
        if sv == Severity::Pass {
            continue;
        }
        let frames = match &iss["frames"] {
            Value::String(t) => format!("f{t} "),
            _ => String::new(),
        };
        let fix = match iss["id"].as_str().unwrap_or("") {
            "SUBJECT_CENTRE_OUT" | "SUBJECT_CUT" | "OCCLUDED" | "SUBJECT_OCCLUDED"
            | "TOO_SMALL" | "TOO_LARGE" => Some(format!(
                "shot frame({}, medium)",
                sub.as_deref().unwrap_or("<subject>")
            )),
            _ => None,
        };
        out.findings.push(issue_line(
            iss["id"].as_str().unwrap_or("?"),
            sv,
            d["camera"].as_str().unwrap_or(""),
            format!("{frames}{}", iss["msg"].as_str().unwrap_or("")),
            fix,
        ));
    }
    let sm = &d["summary"];
    out.answer(Answer::one(
        format!(
            "check {} on {}: {} frames, size {}, coverage min {} mean {}, in frame ≥{}%, occluded ≤{}%",
            d["subject"].as_str().unwrap_or("?"),
            d["camera"].as_str().unwrap_or("?"),
            sm["frames_checked"].as_u64().unwrap_or(0),
            sm["size_class"].as_str().unwrap_or("?"),
            sm["coverage_min"].as_f64().map_or("?".into(), |x| n(x, 2)),
            sm["coverage_mean"].as_f64().map_or("?".into(), |x| n(x, 2)),
            sm["in_frame_min"]
                .as_f64()
                .map_or("?".into(), |x| n(100.0 * x, 0)),
            sm["occlusion_max"]
                .as_f64()
                .map_or("?".into(), |x| n(100.0 * x, 0)),
        ),
        json!({"check": d}),
    ));
    Ok(())
}

fn rel(s: &Session, p: &std::path::Path) -> String {
    p.strip_prefix(&s.dir)
        .unwrap_or(p)
        .to_string_lossy()
        .to_string()
}

fn to_err(e: RenderError) -> Err {
    match e {
        RenderError::NotAvailable(m) => Err::new("NOT_AVAILABLE", m),
        RenderError::Failed(e) => e,
    }
}

/// One WARN line listing what an engine render approximated (never shown as exact).
fn approx_line(items: &[String], what: &str, fix: &str) -> Line {
    let shown: Vec<&str> = items.iter().take(3).map(String::as_str).collect();
    let more = if items.len() > 3 {
        format!(" (+{} more)", items.len() - 3)
    } else {
        String::new()
    };
    issue_line(
        "APPROXIMATED",
        Severity::Warn,
        "engine",
        format!("{what}: {}{more}", shown.join("; ")),
        Some(fix.to_string()),
    )
}

fn render(s: &mut Session, ing: &Ingested, c: &Cmd, ch: Choice, out: &mut Out) -> R<()> {
    let kind = c.pos.first().map_or("proof", String::as_str);
    match kind {
        "labels" => {
            let rd = match (ch, engine_renderer()) {
                (Choice::Blender, _) | (_, None) => blender_renderer(),
                (_, Some(e)) => e,
            };
            let req = ProofRequest {
                preview: false,
                frames: c
                    .kw("frame")
                    .or(c.kw("frames"))
                    .map_or(ing.info.frame_start.to_string(), str::to_string),
                subject: subject(ing, c.kw("subject"))?,
                apply_exposure: false,
                out: LABELS_DIR.into(),
            };
            let l = rd.labels(s, &req).map_err(to_err)?;
            let mut lines = vec![format!(
                "labels {LABELS_DIR} ({} frame{}, {})",
                l.images.len() / 3,
                if l.images.len() == 3 { "" } else { "s" },
                l.run.summary()
            )];
            lines.extend(l.lines);
            out.answer(Answer {
                lines,
                json: json!({"labels": l.raw, "images": l.images, "run": run_json(&l.run)}),
                more: None,
            });
            Ok(())
        }
        "proof" | "preview" => {
            // Proofs and previews: the engine whenever one is registered (auto).
            let rd = match (ch, engine_renderer()) {
                (Choice::Blender, _) | (Choice::Auto, None) => blender_renderer(),
                (_, Some(e)) => e,
                (Choice::Engine, None) => return Err(to_err(RenderError::NotAvailable(
                    "the engine renderer is not in this build".into(),
                ))),
            };
            let preview = kind == "preview";
            let sub = subject(ing, c.kw("subject"))?;
            let apply = !matches!(c.kw("exposure"), Some("keep") | Some("off"));
            let frames = if preview {
                // One frame: the one asked for, else the first of the scene.
                c.kw("frame")
                    .or(c.kw("frames"))
                    .map_or(ing.info.frame_start.to_string(), str::to_string)
            } else {
                c.kw("frames").unwrap_or("auto").to_string()
            };
            let req = ProofRequest {
                preview,
                frames,
                subject: sub,
                apply_exposure: apply,
                out: if preview { PREVIEW_DIR } else { PROOF_DIR }.into(),
            };
            let p = rd.proof(s, &req).map_err(to_err)?;
            let m = &p.metrics;
            let opt = |x: Option<f64>, dp: usize| x.map_or("?".to_string(), |v| n(v, dp));
            let sheet = p
                .contact_sheet
                .as_ref()
                .map_or("(no sheet)".into(), |x| rel(s, x));
            let mut lines = vec![format!(
                "{kind} {sheet} ({} frame{}, {})",
                p.images.len(),
                if p.images.len() == 1 { "" } else { "s" },
                p.run.summary()
            )];
            lines.push(format!(
                "coverage {} occluded {}% clipped {}% key {}{}",
                opt(m.coverage, 2),
                opt(m.occluded.map(|x| 100.0 * x), 0),
                opt(m.clipped_pct, 1),
                opt(m.subject_key, 3),
                match (p.exposure, m.ev_suggest) {
                    (Some((o, nw)), _) =>
                        format!(" exposure {} -> {} EV applied", n(o, 2), n(nw, 2)),
                    (None, Some(ev)) if !apply => {
                        format!(" exposure {} EV suggested (shot render(proof))", n(ev, 2))
                    }
                    _ => String::new(),
                }
            ));
            if !m.black_frames.is_empty() {
                out.findings.push(issue_line(
                    "BLACK_FRAME",
                    Severity::Fail,
                    "",
                    format!("black proof frames {:?}", m.black_frames),
                    Some("shot light(studio_soft)".into()),
                ));
            }
            if m.clipped_pct.is_some_and(|x| x > 1.0) {
                out.findings.push(issue_line(
                    "CLIPPED_HIGHLIGHTS",
                    Severity::Warn,
                    "",
                    format!("{}% of pixels clipped", opt(m.clipped_pct, 1)),
                    Some("shot fix(COLOR_VIEW_STANDARD)".into()),
                ));
            }
            if !p.run.approximations.is_empty() {
                out.findings.push(approx_line(
                    &p.run.approximations,
                    &format!("{kind} look approximated"),
                    &format!("shot render({kind}) renderer=blender"),
                ));
            }
            lines.extend(p.extra.iter().cloned());
            for i in p.contact_sheet.iter().chain(p.images.iter()) {
                out.images.push(i.to_string_lossy().to_string());
            }
            out.answer(Answer {
                lines,
                json: json!({"proof": p.raw, "renderer": rd.name(), "run": run_json(&p.run)}),
                more: None,
            });
            if let Some(id) = &p.push_id {
                let what = match p.exposure {
                    Some((o, nw)) => format!("exposure {} -> {} EV", n(o, 2), n(nw, 2)),
                    None => "exposure".into(),
                };
                record(s, Some(id), what, out)?;
            }
            Ok(())
        }
        "final" => {
            let frames = c.kw("frames").unwrap_or("all").to_string();
            let named_engine = c.kw("engine").or(c.kw("preset"));
            let preset = match named_engine {
                None | Some("cycles") | Some("final_cycles") => "final_cycles",
                Some("eevee") | Some("final_eevee") => "final_eevee",
                Some(o) => {
                    return Err(Err::new(
                        "BAD_ARG",
                        format!("final engine '{o}'; engines: cycles eevee"),
                    ))
                }
            };
            let container = c.kw("container").unwrap_or("png_seq").to_string();
            let budget = match c.kw("budget") {
                Some(b) => b
                    .trim_end_matches('s')
                    .parse::<f64>()
                    .map_err(|_| Err::new("BAD_ARG", "budget=<seconds>"))?,
                None => FINAL_BUDGET_S,
            };
            let req = FinalRequest {
                frames: frames.clone(),
                preset: preset.into(),
                container,
                out: FINAL_DIR.into(),
                budget_s: budget,
            };
            let mut why: Vec<String> = Vec::new();
            let rd: &dyn Renderer = match (ch, engine_renderer()) {
                (Choice::Engine, Some(e)) => {
                    let fid = e.fidelity(s).map_err(to_err)?;
                    if !fid.changes_picture.is_empty() {
                        out.findings.push(approx_line(
                            &fid.changes_picture,
                            "final look approximated (renderer=engine was asked)",
                            &format!("shot render(final, frames={frames}) renderer=blender"),
                        ));
                    }
                    e
                }
                (Choice::Auto, Some(e)) if named_engine.is_none() => {
                    let fid = e.fidelity(s).map_err(to_err)?;
                    if fid.changes_picture.is_empty() {
                        why.push("auto: engine (nothing in this frame needs approximating)".into());
                        e
                    } else {
                        let shown: Vec<&str> =
                            fid.changes_picture.iter().take(3).map(String::as_str).collect();
                        why.push(format!(
                            "auto: Cycles through Blender; the engine would approximate {} item(s): {}{}",
                            fid.changes_picture.len(),
                            shown.join("; "),
                            if fid.changes_picture.len() > 3 { "; …" } else { "" }
                        ));
                        blender_renderer()
                    }
                }
                (Choice::Engine, None) => {
                    return Err(to_err(RenderError::NotAvailable(
                        "the engine renderer is not in this build".into(),
                    )))
                }
                _ => blender_renderer(),
            };
            clear_other_final(&s.dir, rd.name());
            let mut d = rd.render_final(s, &req).map_err(to_err)?;
            if rd.name() == "blender" && d["preset"].is_null() {
                d["preset"] = json!(req.preset);
            }
            // The final renders a snapshot of the working copy: the working copy itself is
            // not changed (no change-list entry).
            let mut lines = vec![final_line(&d, &frames)];
            lines.extend(why);
            out.answer(Answer {
                lines,
                json: json!({"final": d, "renderer": rd.name()}),
                more: None,
            });
            Ok(())
        }
        other => Err(Err::new(
            "BAD_ARG",
            format!(
                "render '{other}'{}; render(proof), render(preview, frame=12), render(labels, frame=12) or render(final, frames=1-48)",
                names::hint(other, ["proof", "preview", "labels", "final"])
            ),
        )),
    }
}

fn run_json(r: &RunInfo) -> Value {
    json!({"renderer": r.renderer, "engine": r.engine, "backend": r.backend, "spp": r.spp,
           "denoiser": r.denoiser, "seconds": r.seconds, "approximations": r.approximations})
}

/// A final job of another renderer in the output directory is removed before a new one
/// starts (a resumed job must never mix frames of two renderers).
fn clear_other_final(dir: &std::path::Path, name: &str) {
    if running_job(dir).is_some() {
        return;
    }
    let out = dir.join(FINAL_DIR);
    let Some(job) = std::fs::read(out.join("forma_job.json"))
        .ok()
        .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
    else {
        return;
    };
    if job["renderer"].as_str().unwrap_or("blender") != name {
        let _ = std::fs::remove_dir_all(&out);
    }
}

fn final_line(d: &Value, frames: &str) -> String {
    let state = d["state"].as_str().unwrap_or("?");
    match state {
        "started" => {
            let on = if d["renderer"].as_str() == Some("engine") {
                format!(
                    " on the engine ({} {}spp{})",
                    d["backend"].as_str().unwrap_or("?"),
                    d["spp"].as_u64().unwrap_or(0),
                    d["denoiser"]
                        .as_str()
                        .filter(|x| *x != "none")
                        .map_or(String::new(), |x| format!("+{x}"))
                )
            } else {
                match d["preset"].as_str() {
                    Some("final_cycles") => " on Blender (Cycles 256spp adaptive+oidn)".into(),
                    Some("final_eevee") => " on Blender (EEVEE)".into(),
                    _ => String::new(),
                }
            };
            return format!(
                "final {FINAL_DIR} started in the background{on} (log {FINAL_LOG}); progress: shot status"
            );
        }
        "starting" => return format!("final {FINAL_DIR} starting; progress: shot status"),
        _ => {}
    }
    let more = match state {
        "paused" => format!("; continue: shot render(final, frames={frames})"),
        "running" => "; progress: shot status".to_string(),
        _ => String::new(),
    };
    let errs = d["errors"].as_array().map_or(0, Vec::len);
    // CONTRACT CHANGE (studio): which renderer, backend, samples and time per frame.
    let run = if d["renderer"].as_str() == Some("engine") {
        let per = d["per_frame_s"]
            .as_object()
            .map(|m| m.values().filter_map(Value::as_f64).collect::<Vec<_>>())
            .filter(|v| !v.is_empty())
            .map_or(String::new(), |v| {
                format!(" {}s/frame", n(v.iter().sum::<f64>() / v.len() as f64, 2))
            });
        format!(
            " (engine {} {}spp{}{per})",
            d["backend"].as_str().unwrap_or("?"),
            d["spp"].as_u64().unwrap_or(0),
            d["denoiser"]
                .as_str()
                .filter(|x| *x != "none")
                .map_or(String::new(), |x| format!("+{x}"))
        )
    } else if let Some(dev) = d["device_used"].as_object() {
        format!(
            " (blender {} {})",
            dev.get("engine").and_then(Value::as_str).unwrap_or("?"),
            dev.get("device").and_then(Value::as_str).unwrap_or("?")
        )
    } else {
        String::new()
    };
    let mp4 = d["outputs"]["mp4"]
        .as_str()
        .and_then(|m| {
            Path::new(m)
                .file_name()
                .map(|f| f.to_string_lossy().to_string())
        })
        .map_or(String::new(), |f| format!(", mp4 {FINAL_DIR}/{f}"));
    format!(
        "final {FINAL_DIR} {}/{} frames, {state}{}{run}{mp4}{more}",
        d["frames_done"].as_u64().unwrap_or(0),
        d["frames_total"].as_u64().unwrap_or(0),
        if errs > 0 {
            format!(", {errs} error(s)")
        } else {
            String::new()
        }
    )
}

fn status(s: &mut Session, out: &mut Out) -> R<()> {
    let d = final_status(&s.dir)?;
    out.answer(Answer::one(final_line(&d, "…"), json!({"status": d})));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_calls_and_options() {
        let (c, o) = parse(
            "frame(hero, medium) light(three_point); render(final, frames=1-48) renderer=engine",
        )
        .expect("parse");
        assert_eq!(c.len(), 3);
        assert_eq!(c[0].pos, vec!["hero", "medium"]);
        assert_eq!(c[2].kw("frames"), Some("1-48"));
        assert_eq!(o, vec![("renderer".to_string(), "engine".to_string())]);
        let (c, _) = parse("preflight").expect("parse");
        assert_eq!(c[0].name, "preflight");
        assert!(parse("frame(hero").is_err());
        assert!(parse("").is_err());
    }
}
