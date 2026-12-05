"""World-Bench T4, our arm: drive ONLY the forma-world CLI on each built scenario, then grade.

  python bench/world/ours/run_ours.py [--stages build,run,verify,render,compose,report,curate]
                                      [--jobs 3] [--only S1_flat_walk,S6_sit_stand] [--bin PATH]

For every scenario x rig instance of run_baselines.py (seed 0):
  1. `forma-world world open <scenario>/scene.blend` into a fresh session (the scenario file is
     never written: its sha256 is checked before and after), then every line of
     `scripts/<scenario>.txt` as `forma-world <tool> <text>` (fixed scripts: no per-rig tuning).
  2. The session's working copy is the result (`run.blend`); `verify_blend.py` grades it
     unchanged, exactly like B0/B1.
  3. Evidence: render/evidence.py, then compose.py B0 | B1 | ours.
Outputs: results/ours_motion.{md,json} next to this file, curated sheets in evidence/ (<= 8 MB).
Scratch (sessions, runs, renders) goes under the bench scratch root (common/paths.py) + /ours.
Requires FORMA_BLENDER_PY (or FORMA_BLENDER) for the forma-world worker; defaults to WB_PYTHON.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

OURS = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(OURS)
REPO = os.path.dirname(os.path.dirname(BENCH))
sys.path.insert(0, BENCH)

from common import paths  # noqa: E402
from report import IDS, SHORT, _cell  # noqa: E402
from run_baselines import RIG_SUBSET, RIGS, inst_name, instances, label, modes_for, run_dir  # noqa: E402
from scenarios.specs import KEY_METRICS, SCENARIOS  # noqa: E402

PY = paths.PY
SCR = os.path.join(paths.SCRATCH, "ours")
RUNS = os.path.join(SCR, "runs")
EVID = os.path.join(SCR, "evidence")
RESULTS = os.path.join(OURS, "results")
EVIDENCE = os.path.join(OURS, "evidence")
SCRIPTS = os.path.join(OURS, "scripts")
MODE = "OURS"
EVIDENCE_BUDGET = 8_000_000


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def script_lines(scenario):
    out = []
    with open(os.path.join(SCRIPTS, f"{scenario}.txt")) as f:
        for ln in f:
            ln = ln.strip()
            if ln and not ln.startswith("#"):
                tool, _, text = ln.partition(" ")
                out.append((tool, text.strip()))
    return out


def sh(cmd, env=None, check=True):
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=BENCH, env=env)
    if check and r.returncode != 0:
        raise RuntimeError(f"command failed: {' '.join(cmd)}\n{r.stdout[-1500:]}{r.stderr[-3000:]}")
    return r


def pmap(fn, items, jobs):
    errs = []
    with ThreadPoolExecutor(jobs) as ex:
        futs = {ex.submit(fn, it): it for it in items}
        for fu in futs:
            try:
                fu.result()
            except Exception as e:  # noqa: BLE001 -- one broken run must not hide the others
                errs.append((futs[fu], str(e)))
                print("ERROR", futs[fu], str(e)[:800], flush=True)
    return errs


def ours_dir(s, r, seed):
    return os.path.join(RUNS, inst_name(s, r, seed))


def stage_build(a, insts):
    if a.bin_given:
        return []
    r = sh(["cargo", "build", "--release", "-p", "forma-world"], check=False)
    if r.returncode != 0:
        raise RuntimeError(r.stderr[-3000:])
    print("built", a.bin, flush=True)
    return []


def stage_run(a, insts):
    env = dict(os.environ)
    if not env.get("FORMA_BLENDER_PY") and not env.get("FORMA_BLENDER"):
        env["FORMA_BLENDER_PY"] = PY

    def one(it):
        s, r, seed = it
        scen = os.path.join(paths.SCEN_OUT, inst_name(s, r, seed))
        blend = os.path.join(scen, "scene.blend")
        d = ours_dir(s, r, seed)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        sess = os.path.join(d, "session")
        before = sha256(blend)
        calls = [("world", f"open {blend}")] + script_lines(s)
        log = []
        t0 = time.time()
        for tool, text in calls:
            t1 = time.time()
            p = sh([a.bin, tool, text, "--session", sess, "--json"], env=env, check=False)
            try:
                js = json.loads(p.stdout)
            except json.JSONDecodeError:
                js = {"text": p.stdout, "stderr": p.stderr[-2000:]}
            log.append({"tool": tool, "text": text, "exit": p.returncode, "reply": js.get("text", ""),
                        "summary": js.get("summary"), "wall_s": round(time.time() - t1, 3)})
        after = sha256(blend)
        work = os.path.join(sess, "work.blend")
        shutil.copy(work, os.path.join(d, "run.blend"))
        shutil.copy(os.path.join(scen, "task.json"), os.path.join(d, "task.json"))
        acts = [c for c in log if c["tool"] == "act"]
        last = acts[-1] if acts else {}
        summ = last.get("summary") or {}
        rec = {"instance": inst_name(s, r, seed), "scenario": s, "rig": r, "seed": seed, "calls": log,
               "original_sha256_before": before, "original_sha256_after": after,
               "original_untouched": before == after, "wall_s": round(time.time() - t0, 2),
               "act_ok": bool(acts) and all(c["exit"] == 0 for c in acts),
               "written": bool(summ.get("written")), "push_id": summ.get("push_id"),
               "lint": summ.get("lint"), "bake": summ.get("bake"),
               "frames": summ.get("frames"), "error": None}
        if acts and not rec["act_ok"]:
            bad = next(c for c in acts if c["exit"] != 0)
            rec["error"] = next((ln.strip() for ln in bad["reply"].splitlines() if ln.strip().startswith("ERR")),
                                bad["reply"].strip()[:300])
        with open(os.path.join(d, "ours.json"), "w") as f:
            json.dump(rec, f, indent=1)
        with open(os.path.join(d, "transcript.txt"), "w") as f:
            for c in log:
                f.write(f"$ forma-world {c['tool']} \"{c['text']}\"\n{c['reply']}\n")
        if not rec["original_untouched"]:
            raise RuntimeError(f"{blend} was modified")
        print("run", rec["instance"], "written" if rec["written"] else f"not written ({rec['error']})",
              f"({rec['wall_s']:.1f}s)", flush=True)
    return pmap(one, insts, a.jobs)


def stage_verify(a, insts):
    def one(it):
        s, r, seed = it
        d = ours_dir(s, r, seed)
        out = sh([PY, "verify_blend.py", "--blend", os.path.join(d, "run.blend"), "--truth",
                  os.path.join(paths.RIGS_OUT, f"rig_{r}.truth.json"), "--task", os.path.join(d, "task.json"),
                  "--out", os.path.join(d, "verify"), "--label", f"{MODE} | {r}"]).stdout
        print([ln for ln in out.splitlines() if ln.startswith("VERIFY")][-1], flush=True)
    return pmap(one, insts, a.jobs)


def stage_render(a, insts):
    def one(it):
        s, r, seed = it
        d = ours_dir(s, r, seed)
        out = os.path.join(EVID, inst_name(s, r, seed), MODE)
        cmd = [PY, "render/evidence.py", "--blend", os.path.join(d, "run.blend"), "--task", os.path.join(d, "task.json"),
               "--overlay", os.path.join(d, "verify", "overlay.npz"), "--out", out, "--label", label(s, r, "ours"),
               "--res", "640x360" if r == "mixamo" else "480x270"]
        sh(cmd)
        print("evidence", inst_name(s, r, seed), flush=True)
    return pmap(one, insts, a.jobs)


def stage_compose(a, insts):
    def one(it):
        s, r, seed = it
        base = os.path.join(paths.EVID_OUT, "baseline", inst_name(s, r, seed))
        runs = [os.path.join(base, m) for m in ("B0", "B1")] + [os.path.join(EVID, inst_name(s, r, seed), MODE)]
        caps = [label(s, r, m) for m in ("B0", "B1")] + [label(s, r, "ours")]
        sh([PY, "compose.py", "--runs", *runs, "--captions", *caps,
            "--out", os.path.join(EVID, inst_name(s, r, seed), "side_by_side")])
    return pmap(one, insts, a.jobs)


def load_metrics(d):
    p = os.path.join(d, "verify", "metrics.json")
    if not os.path.exists(p):
        return None
    M = json.load(open(p))
    return {"verdict": M["verdict"], "key_verdict": M["key_verdict"], "score_r3": M["score_r3"],
            "metrics": {x["id"]: {k: x[k] for k in ("verdict", "value", "unit", "worst_frames", "message")}
                        for x in M["metrics"]}}


def collect(insts):
    rows = []
    for s, r, seed in insts:
        for m in modes_for(r):
            if m == "B0DEF":
                continue
            met = load_metrics(run_dir(s, r, seed, m))
            rows.append({"scenario": s, "rig": r, "seed": seed, "mode": m, **(met or {"verdict": "MISSING"})})
        d = ours_dir(s, r, seed)
        met = load_metrics(d)
        o = json.load(open(os.path.join(d, "ours.json"))) if os.path.exists(os.path.join(d, "ours.json")) else {}
        rows.append({"scenario": s, "rig": r, "seed": seed, "mode": MODE, **(met or {"verdict": "ERROR"}),
                     "ours": {k: o.get(k) for k in ("written", "push_id", "lint", "bake", "frames", "error", "wall_s",
                                                    "original_untouched")}})
    return rows


def lint_cell(o):
    li = (o or {}).get("lint") or {}
    if not li:
        return "—"
    return f"{li.get('worst', '?').upper()} {li.get('fails', 0)}F {li.get('warns', 0)}W"


def bake_cell(o):
    b = (o or {}).get("bake") or {}
    if not b:
        return "—"
    return f"{b['max_rot_deg']:.1e}° / {b['max_pos_mm']:.1e} mm"


def stage_report(a, insts):
    rows = collect(insts)
    os.makedirs(RESULTS, exist_ok=True)
    gen = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    out = {"schema": "forma-world-bench/ours-results@1", "generated_utc": gen,
           "verdict_rule": "as results/baseline_motion.md (verifier unchanged)", "runs": rows}
    get = lambda s, r, m: next((x for x in rows if x["scenario"] == s and x["rig"] == r and x["mode"] == m), None)  # noqa: E731
    L = ["# Our motion results vs baselines (B0 / B1 / ours) — World-Bench T4", "",
         f"Generated {gen} by `ours/run_ours.py`. Verifier `verify_blend.py` unchanged; every number is measured from "
         "Blender-evaluated data of the saved `.blend`. Our arm drives only the `forma-world` CLI with the fixed scripts "
         "in `ours/scripts/` (one per scenario, all rigs); `force` writes clips our own lint FAILs, and our lint verdict "
         "is listed next to the verifier's. B0/B1 numbers are read from the baseline runs.", "",
         "Cell format: `P|W|F value` (value in the metric's unit, see README). `*` marks a key metric. `-` = not applicable.",
         ""]
    L += ["## 1. Scenario × verdict (rig a = Mixamo-style adult, seed 0)", "",
          "| scenario | B0 key | B1 key | ours key | ours overall | key metrics failing (ours) | our lint | bake read-back | written |",
          "|---|---|---|---|---|---|---|---|---|"]
    n_pass = 0
    for s in SCENARIOS:
        b0, b1, us = get(s, "mixamo", "B0"), get(s, "mixamo", "B1"), get(s, "mixamo", MODE)
        if not us:
            continue
        km = list(dict.fromkeys(KEY_METRICS[s] + ["M13_task"]))
        kf = [SHORT[k] for k in km if us.get("metrics", {}).get(k, {}).get("verdict") == "FAIL"]
        n_pass += us.get("key_verdict") == "PASS"
        o = us.get("ours") or {}
        wr = "yes" if o.get("written") else f"no: {o.get('error') or '—'}"
        L.append(f"| {s} | {(b0 or {}).get('key_verdict', '?')} | {(b1 or {}).get('key_verdict', '?')} | "
                 f"{us.get('key_verdict', us['verdict'])} | {us['verdict']} | {', '.join(kf) or '—'} | {lint_cell(o)} | "
                 f"{bake_cell(o)} | {wr} |")
    L += ["", f"Ours key verdict PASS in **{n_pass} / {len(SCENARIOS)}** scenarios (gate: ≥ 10 of 12).", ""]

    L += ["## 2. Per-metric matrix (rig a, seed 0)", "",
          "| run | " + " | ".join(SHORT[i] for i in IDS) + " | score |", "|---|" + "---|" * (len(IDS) + 1)]
    for s in SCENARIOS:
        for m in ("B0", "B1", MODE):
            r = get(s, "mixamo", m)
            if not r or "metrics" not in r:
                continue
            cells = [(_cell(r["metrics"].get(i)) + ("*" if i in KEY_METRICS[s] else "")) for i in IDS]
            L.append(f"| {s} {'ours' if m == MODE else m} | " + " | ".join(cells) + f" | {r['score_r3']} |")
    L.append("")

    L += ["## 5. Rig styles (S1 / S3 / S6 / S8, seed 0)", "",
          "| scenario | rig | mode | key verdict | " + " | ".join(SHORT[i] for i in IDS) + " | our lint | written |",
          "|---|---|---|---|" + "---|" * (len(IDS) + 2)]
    for s in RIG_SUBSET:
        for r in RIGS[1:]:
            for m in ("B0", "B1", MODE):
                x = get(s, r, m)
                if not x or "metrics" not in x:
                    continue
                cells = [{"PASS": "P", "WARN": "W", "FAIL": "F", "N/A": "-"}[x["metrics"][i]["verdict"]]
                         if i in x["metrics"] else " " for i in IDS]
                o = x.get("ours") or {}
                extra = f" | {lint_cell(o)} | {'yes' if o.get('written') else 'no'}" if m == MODE else " | | "
                L.append(f"| {s} | {r} | {'ours' if m == MODE else m} | {x['key_verdict']} | " + " | ".join(cells) + extra + " |")
    L.append("")

    errs = [x for x in rows if x["mode"] == MODE and (x.get("ours") or {}).get("error")]
    L += ["## Not written", "", "Scripts whose `act` call wrote nothing. The verifier then grades the unchanged, unanimated scene: "
          "its P cells and 0.5 scores in those rows measure a character standing still, not our motion. "
          "Every such row still fails its key metric (M13: the task was not done).", ""]
    for x in errs:
        L.append(f"* {x['scenario']} / {x['rig']}: `{x['ours']['error']}`")
    if not errs:
        L.append("* none")
    L.append("")
    untouched = all((x.get("ours") or {}).get("original_untouched") for x in rows if x["mode"] == MODE)
    L += [f"Scenario `.blend` files untouched (sha256 before = after) in every run: **{'yes' if untouched else 'NO'}**.", ""]
    with open(os.path.join(RESULTS, "ours_motion.json"), "w") as f:
        json.dump(out, f, indent=1)
    with open(os.path.join(RESULTS, "ours_motion.md"), "w") as f:
        f.write("\n".join(L))
    print("wrote", os.path.join(RESULTS, "ours_motion.md"), flush=True)
    return []


def stage_curate(a, insts):
    """Side-by-side sheets (all instances) and strobes (rig a), within the evidence budget."""
    if os.path.isdir(EVIDENCE):
        shutil.rmtree(EVIDENCE)
    picks = []
    for s, r, seed in insts:
        src = os.path.join(EVID, inst_name(s, r, seed), "side_by_side")
        dst = os.path.join(EVIDENCE, inst_name(s, r, seed))
        picks.append((os.path.join(src, "sheet.jpg"), os.path.join(dst, "sheet_B0_B1_ours.jpg"), 0))
        if r == "mixamo":
            picks.append((os.path.join(src, "strobe.jpg"), os.path.join(dst, "strobe_B0_B1_ours.jpg"), 1))
    total = 0
    for prio in (0, 1):
        for sp, dp, p in picks:
            if p != prio or not os.path.exists(sp):
                continue
            sz = os.path.getsize(sp)
            if total + sz > EVIDENCE_BUDGET:
                print("evidence budget reached; skipped", dp, flush=True)
                continue
            os.makedirs(os.path.dirname(dp), exist_ok=True)
            shutil.copy(sp, dp)
            total += sz
    print(f"curated evidence: {total / 1e6:.1f} MB", flush=True)
    return []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stages", default="build,run,verify,render,compose,report,curate")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--only", default="", help="comma-separated scenarios")
    ap.add_argument("--bin", default="")
    a = ap.parse_args()
    a.bin_given = bool(a.bin)
    a.bin = os.path.abspath(a.bin) if a.bin else os.path.join(REPO, "target", "release", "forma-world")
    insts = instances([0])
    if a.only:
        keep = set(a.only.split(","))
        insts = [x for x in insts if x[0] in keep]
    for d in (RUNS, EVID, RESULTS):
        os.makedirs(d, exist_ok=True)
    t0 = time.time()
    errors = {}
    for st in a.stages.split(","):
        ts = time.time()
        print(f"== stage {st}", flush=True)
        e = globals()[f"stage_{st}"](a, insts)
        if e:
            errors[st] = e
        print(f"== stage {st} done in {time.time() - ts:.0f}s", flush=True)
    print(f"total {time.time() - t0:.0f}s; errors: {json.dumps({k: len(v) for k, v in errors.items()})}")


if __name__ == "__main__":
    main()
