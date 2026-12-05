"""Regenerate the real-motion control study from scratch.

  python run_controls.py [--stages fetch,prep,build,verify,analyze,evidence,lint,retarget,report,judge_v2] [--jobs 2]

Environment: $WB_PYTHON = a Python with bpy 5.x, numpy, scipy, matplotlib (the bench venv; default: the running
interpreter); $WB_CONTROL_SCRATCH = scratch root (default <tmp>/wb-control). Raw downloads go to <scratch>/raw (own
directory, untrusted, read only by `python -I` stages). The lint stage builds lint_runner/ with cargo (release,
CARGO_TARGET_DIR=<scratch>/target). Committed outputs: bench/world/controls/results/*.json|md, RESULTS.md tables
(between the TABLES markers) and bench/world/controls/evidence/*.

Judge versions: the committed v1 study (results/*_v1.*) was produced with judge v1; `verify` and `report` now run the
current judge (v2) and `analyze` stays pinned to judge v1 (verifier/metrics_v1.py). `judge_v2` writes the v2
validation (results/{noise,controls,negative}_v2.json, results/tables_v2.md, evidence/negative_v2.png).
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(BENCH))
sys.path.insert(0, HERE)

from clips import CLIPS  # noqa: E402

PY = os.environ.get("WB_PYTHON", sys.executable)
SCR = os.environ.get("WB_CONTROL_SCRATCH", os.path.join(tempfile.gettempdir(), "wb-control"))
RAW, PREP, RUNS = (os.path.join(SCR, d) for d in ("raw", "prep", "runs"))
RESULTS = os.path.join(HERE, "results")
EVID = os.path.join(HERE, "evidence")
CONDS = [("B", 120), ("B", 24), ("A", 120), ("A", 24)]


def sh(cmd, log=None, env=None):
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=SCR, env=env)
    if log:
        with open(log, "w") as f:
            f.write(r.stdout + r.stderr)
    if r.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}")
    return r.stdout


def run_dir(cid, floor, fps):
    return os.path.join(RUNS, f"{cid}_{floor}_{fps}")


def build_one(job):
    cid, floor, fps = job
    d = run_dir(cid, floor, fps)
    cam = ["--camera"] if (floor == "B" and fps == 24) else []
    sh([PY, "-I", os.path.join(HERE, "build_control.py"), "--prep", os.path.join(PREP, cid), "--floor", floor,
        "--fps", str(fps), "--out", d] + cam, os.path.join(SCR, "logs", f"build_{cid}_{floor}_{fps}.log"))
    return job


def verify_one(job):
    cid, floor, fps = job
    d = run_dir(cid, floor, fps)
    sh([PY, "-I", os.path.join(BENCH, "verify_blend.py"), "--blend", os.path.join(d, "control.blend"),
        "--truth", os.path.join(d, "truth.json"), "--task", os.path.join(d, "task.json"), "--out", os.path.join(d, "verify"),
        "--label", f"{cid} floor {floor} {fps} fps"], os.path.join(SCR, "logs", f"verify_{cid}_{floor}_{fps}.log"))
    return job


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stages", default="fetch,prep,build,verify,analyze,evidence,lint,retarget,report")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--clips", default="")
    a = ap.parse_args()
    st = a.stages.split(",")
    os.makedirs(os.path.join(SCR, "logs"), exist_ok=True)
    if "lint" in st:
        env = dict(os.environ, CARGO_TARGET_DIR=os.path.join(SCR, "target"), CARGO_BUILD_JOBS=str(min(2, a.jobs)))
        sh(["cargo", "build", "--release", "--manifest-path", os.path.join(HERE, "lint_runner", "Cargo.toml")],
           os.path.join(SCR, "logs", "cargo.log"), env)
    clips = [c for c in CLIPS if not a.clips or c["id"] in a.clips.split(",")]
    jobs = [(c["id"], fl, fps) for c in clips for fl, fps in CONDS]
    if "fetch" in st:
        print(sh([PY, "-I", os.path.join(HERE, "fetch.py"), "--out", RAW]))
    if "prep" in st:
        print(sh([PY, "-I", os.path.join(HERE, "prep.py"), "--raw", RAW, "--out", PREP]))
    with ThreadPoolExecutor(max_workers=min(2, a.jobs)) as ex:
        if "build" in st:
            for j in ex.map(build_one, jobs):
                print("built", *j, flush=True)
        if "verify" in st:
            for j in ex.map(verify_one, jobs):
                m = json.load(open(os.path.join(run_dir(*j), "verify", "metrics.json")))
                print("verified", *j, m["verdict"], " ".join(f"{x['id'].split('_')[0]}:{x['verdict'][0]}" for x in m["metrics"]), flush=True)
    for stage, script, extra in (("analyze", "analyze.py", []), ("evidence", "evidence.py", []), ("lint", "lint.py", []),
                                 ("retarget", "retarget.py", []), ("report", "report.py", []),
                                 ("judge_v2", "judge_v2.py", ["--stages", "noise,positive,negative"])):
        if stage in st:
            print(sh([PY, "-I", os.path.join(HERE, script), "--scratch", SCR] + extra))


if __name__ == "__main__":
    main()
