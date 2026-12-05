"""World-Bench T4 baseline run: fixtures -> scenarios -> B0/B1 -> verifier -> evidence -> tables.

  python run_baselines.py [--stages rigs,scenes,baselines,verify,render,compose,calib,report,curate]
                          [--jobs 4] [--seeds 0] [--extra-seeds 1,2]

Everything generated goes under the scratch root (common/paths.py); only results/*.json|md and a
curated subset of evidence/baseline/ are meant for git.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from common import paths  # noqa: E402
from scenarios.specs import KEY_METRICS, SCENARIOS  # noqa: E402

HERE = paths.BENCH
PY = paths.PY
RIGS = ["mixamo", "rigify", "unreal", "generic", "mixamo_child"]
RIG_SUBSET = ["S1_flat_walk", "S3_stairs_up", "S6_sit_stand", "S8_jump_down"]
HERO = {"S3_stairs_up": "0.55", "S6_sit_stand": "0.3", "S8_jump_down": "0.55"}  # fraction of the clip


def instances(seeds):
    out = []
    for seed in seeds:
        for s in SCENARIOS:
            out.append((s, "mixamo", seed))
        if seed == seeds[0]:
            for r in RIGS[1:]:
                for s in RIG_SUBSET:
                    out.append((s, r, seed))
    return out


CONTROL_CLIP = ["S1_flat_walk", "S10_lunar_walk"]


def modes_for(rig):
    """Baseline modes (rendered and compared)."""
    return ["B0", "B1", "B0DEF"] if rig == "rigify" else ["B0", "B1"]


def all_modes(s, rig, seed, first_seed=0):
    """Baselines plus verifier controls (not rendered): HOLD everywhere on mixamo seed 0, CLIP on walks."""
    m = list(modes_for(rig))
    if rig == "mixamo" and seed == first_seed:
        m.append("HOLD")
        if s in CONTROL_CLIP:
            m.append("CLIP")
    return m


def sh(cmd, log=None):
    t = time.time()
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=HERE)
    if r.returncode != 0:
        tail = (r.stdout[-1500:] + r.stderr[-3000:])
        raise RuntimeError(f"command failed: {' '.join(cmd)}\n{tail}")
    if log:
        with open(log, "w") as f:
            f.write(r.stdout[-20000:])
    return r.stdout, time.time() - t


def pmap(fn, items, jobs):
    errs = []
    with ThreadPoolExecutor(jobs) as ex:
        futs = {ex.submit(fn, it): it for it in items}
        for fu in futs:
            try:
                fu.result()
            except Exception as e:  # noqa: BLE001 -- report and continue: one broken run must not hide others
                errs.append((futs[fu], str(e)))
                print("ERROR", futs[fu], str(e)[:800], flush=True)
    return errs


def inst_name(s, r, seed):
    return f"{s}__{r}__s{seed}"


def run_dir(s, r, seed, mode):
    return os.path.join(paths.RUNS_OUT, f"{inst_name(s, r, seed)}__{mode}")


def stage_rigs(a):
    def one(r):
        style, _, var = r.partition("_")
        cmd = [PY, "rigs/build_rig.py", "--style", style, "--out", paths.RIGS_OUT]
        if var:
            cmd += ["--variant", var]
        sh(cmd)
        print("rig", r, flush=True)
    return pmap(one, RIGS, a.jobs)


def stage_scenes(a, insts):
    def one(it):
        s, r, seed = it
        sh([PY, "scenarios/build.py", "--scenario", s, "--rig", r, "--seed", str(seed), "--rigs-dir", paths.RIGS_OUT,
            "--out", paths.SCEN_OUT])
    return pmap(one, insts, a.jobs)


def stage_baselines(a, insts):
    items = [(s, r, seed, m) for s, r, seed in insts for m in all_modes(s, r, seed, a.seeds[0])]

    def one(it):
        s, r, seed, m = it
        out, dt = sh([PY, "baselines/run.py", "--scene", os.path.join(paths.SCEN_OUT, inst_name(s, r, seed)), "--mode", m,
                      "--out", run_dir(s, r, seed, m)])
        print(out.strip().splitlines()[-1], f"({dt:.1f}s)", flush=True)
    return pmap(one, items, a.jobs)


def stage_verify(a, insts):
    items = [(s, r, seed, m) for s, r, seed in insts for m in all_modes(s, r, seed, a.seeds[0])]

    def one(it):
        s, r, seed, m = it
        d = run_dir(s, r, seed, m)
        out, dt = sh([PY, "verify_blend.py", "--blend", os.path.join(d, "run.blend"), "--truth",
                      os.path.join(paths.RIGS_OUT, f"rig_{r}.truth.json"), "--task", os.path.join(d, "task.json"),
                      "--out", os.path.join(d, "verify"), "--label", f"{m} | {r}", "--x-cache", os.path.join(d, "X.pkl")])
        print([ln for ln in out.splitlines() if ln.startswith("VERIFY")][-1], f"({dt:.1f}s)", flush=True)
    return pmap(one, items, a.jobs)


def label(s, r, m):
    return f"{m} | {r} | {s.split('_', 1)[0]}"


def stage_render(a, insts):
    items = [(s, r, seed, m) for s, r, seed in insts if seed == a.seeds[0] for m in modes_for(r)]

    def one(it):
        s, r, seed, m = it
        d = run_dir(s, r, seed, m)
        out = os.path.join(paths.EVID_OUT, "baseline", inst_name(s, r, seed), m)
        cmd = [PY, "render/evidence.py", "--blend", os.path.join(d, "run.blend"), "--task", os.path.join(d, "task.json"),
               "--overlay", os.path.join(d, "verify", "overlay.npz"), "--out", out, "--label", label(s, r, m),
               "--res", "640x360" if r == "mixamo" else "480x270"]
        if r == "mixamo" and s in HERO and m in ("B0", "B1"):
            n = json.load(open(os.path.join(d, "baseline.json")))["frames"]
            cmd += ["--hero", str(max(1, int(float(HERO[s]) * n)))]
        _, dt = sh(cmd)
        print("evidence", inst_name(s, r, seed), m, f"({dt:.0f}s)", flush=True)
    return pmap(one, items, a.jobs)


def stage_compose(a, insts):
    items = [(s, r, seed) for s, r, seed in insts if seed == a.seeds[0]]

    def one(it):
        s, r, seed = it
        base = os.path.join(paths.EVID_OUT, "baseline", inst_name(s, r, seed))
        runs = [os.path.join(base, m) for m in modes_for(r)]
        sh([PY, "compose.py", "--runs", *runs, "--captions", *[label(s, r, m) for m in modes_for(r)],
            "--out", os.path.join(base, "side_by_side")])
    return pmap(one, items, a.jobs)


def stage_calib(a):
    sh([PY, "verifier/calibrate.py", "--rigs-dir", paths.RIGS_OUT, "--out", paths.RESULTS])


def collect(a, insts):
    rows = []
    for s, r, seed in insts:
        for m in all_modes(s, r, seed, a.seeds[0]):
            d = run_dir(s, r, seed, m)
            p = os.path.join(d, "verify", "metrics.json")
            if not os.path.exists(p):
                rows.append({"scenario": s, "rig": r, "seed": seed, "mode": m, "verdict": "ERROR"})
                continue
            M = json.load(open(p))
            B = json.load(open(os.path.join(d, "baseline.json")))
            rows.append({"scenario": s, "rig": r, "seed": seed, "mode": m, "verdict": M["verdict"], "key_verdict": M["key_verdict"],
                         "score_r3": M["score_r3"], "metrics": {x["id"]: {k: x[k] for k in ("verdict", "value", "unit", "worst_frames", "message")}
                                                                 for x in M["metrics"]},
                         "baseline": {k: B[k] for k in ("role_source", "frames", "duration_s", "keying_readback_max_pos_err_m",
                                                        "keying_readback_max_ang_err_deg", "b1_ik_unreached_max_m")},
                         "rolemap": B["rolemap"]})
    return rows


def stage_report(a, insts):
    from report import write_report
    rows = collect(a, insts)
    write_report(rows, a)


def stage_curate(a, insts):
    """Copy a small curated evidence set (mixamo, seed 0: sheets, strobes, side-by-side, mp4s, hero frames)."""
    dst_root = os.path.join(paths.EVIDENCE, "baseline")
    if os.path.isdir(dst_root):
        for n in os.listdir(dst_root):
            p = os.path.join(dst_root, n)
            if os.path.isdir(p):
                shutil.rmtree(p)
    total = 0
    for s, r, seed in insts:
        if seed != a.seeds[0]:
            continue
        src = os.path.join(paths.EVID_OUT, "baseline", inst_name(s, r, seed))
        dst = os.path.join(dst_root, inst_name(s, r, seed))
        os.makedirs(dst, exist_ok=True)
        picks = []
        if r == "mixamo":
            picks += [("side_by_side/sheet.jpg", "sheet_B0_vs_B1.jpg"), ("side_by_side/strobe.jpg", "strobe_B0_vs_B1.jpg"),
                      ("side_by_side/clip.mp4", "clip_B0_vs_B1.mp4")]
            for m in ("B0", "B1"):
                for f in os.listdir(os.path.join(src, m)):
                    if f.startswith("hero_"):
                        picks.append((f"{m}/{f}", f"{m}_{f}"))
        else:
            picks += [("side_by_side/sheet.jpg", "sheet_side_by_side.jpg"), ("side_by_side/strobe.jpg", "strobe_side_by_side.jpg")]
        for sp, dn in picks:
            p = os.path.join(src, sp)
            if os.path.exists(p):
                shutil.copy(p, os.path.join(dst, dn))
                total += os.path.getsize(p)
    print(f"curated evidence: {total / 1e6:.1f} MB", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stages", default="rigs,scenes,baselines,verify,render,compose,calib,report,curate")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--extra-seeds", default="1,2", help="mixamo-only metric runs (no evidence) to show seed robustness")
    a = ap.parse_args()
    a.seeds = [int(x) for x in a.seeds.split(",")]
    extra = [int(x) for x in a.extra_seeds.split(",") if x]
    insts = instances(a.seeds) + [(s, "mixamo", sd) for sd in extra for s in SCENARIOS]
    a.all_insts = insts
    for d in (paths.RIGS_OUT, paths.SCEN_OUT, paths.RUNS_OUT, paths.EVID_OUT, paths.RESULTS):
        paths.mkdir(d)
    t0 = time.time()
    errors = {}
    for st in a.stages.split(","):
        ts = time.time()
        print(f"== stage {st}", flush=True)
        fn = globals()[f"stage_{st}"]
        e = fn(a) if st in ("rigs", "calib") else fn(a, insts)
        if e:
            errors[st] = e
        print(f"== stage {st} done in {time.time() - ts:.0f}s", flush=True)
    print(f"total {time.time() - t0:.0f}s; errors: {json.dumps({k: len(v) for k, v in errors.items()})}")
    _ = KEY_METRICS


if __name__ == "__main__":
    main()
