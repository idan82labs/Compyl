"""One-scenario inner loop for the motion track: plan -> bake -> verify -> metric table.

  python bench/world/ours/loop.py S1_flat_walk__mixamo__s0 [--bin PATH] [--act "CharacterRig: walk(...)"]
                                  [--out DIR] [--skip-run] [--n 4]

Runs exactly what run_ours.py runs for one instance (fresh session, `world open`, then every line of
scripts/<scenario>.txt through the forma-world CLI), copies the session's working .blend, grades it
with the unchanged verify_blend.py, and prints one compact table: the referee's metrics (value, verdict,
worst frames, first events) next to our own lint summary. Any seed of any built scenario instance works
(run_ours.py only runs seed 0). Writes nothing outside --out (default: the bench scratch root /loop).
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

OURS = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(OURS)
REPO = os.path.dirname(os.path.dirname(BENCH))
sys.path.insert(0, BENCH)

from common import paths  # noqa: E402
from scenarios.specs import KEY_METRICS  # noqa: E402

SCRIPTS = os.path.join(OURS, "scripts")


def script_lines(scenario, act=None):
    out = []
    with open(os.path.join(SCRIPTS, f"{scenario}.txt")) as f:
        for ln in f:
            ln = ln.strip()
            if ln and not ln.startswith("#"):
                tool, _, text = ln.partition(" ")
                if tool == "act" and act is not None:
                    text = act
                out.append((tool, text.strip()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("instance")
    ap.add_argument("--bin", default=os.path.join(REPO, "target", "release", "forma-world"))
    ap.add_argument("--act", default=None, help="replace the script's act text")
    ap.add_argument("--out", default=os.path.join(paths.SCRATCH, "loop"))
    ap.add_argument("--skip-run", action="store_true", help="re-verify the last run.blend only")
    ap.add_argument("--json", action="store_true", help="print the raw metrics.json path at the end")
    a = ap.parse_args()
    scenario, rig, _seed = a.instance.split("__")
    scen = os.path.join(paths.SCEN_OUT, a.instance)
    d = os.path.join(a.out, a.instance)
    env = dict(os.environ)
    env.setdefault("FORMA_BLENDER_PY", paths.PY)
    t0 = time.time()
    lint = None
    if not a.skip_run:
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        sess = os.path.join(d, "session")
        calls = [("world", f"open {os.path.join(scen, 'scene.blend')}")] + script_lines(scenario, a.act)
        for tool, text in calls:
            p = subprocess.run([a.bin, tool, text, "--session", sess, "--json"], capture_output=True, text=True,
                               cwd=BENCH, env=env)
            try:
                js = json.loads(p.stdout)
            except json.JSONDecodeError:
                js = {"text": p.stdout + p.stderr[-2000:]}
            txt = js.get("text", "")
            if tool == "act":
                lint = txt
            print(f"$ {tool} {text}  [exit {p.returncode}]")
            for ln in txt.splitlines()[:14]:
                print("   " + ln)
        shutil.copy(os.path.join(sess, "work.blend"), os.path.join(d, "run.blend"))
        shutil.copy(os.path.join(scen, "task.json"), os.path.join(d, "task.json"))
    t1 = time.time()
    p = subprocess.run([paths.PY, "verify_blend.py", "--blend", os.path.join(d, "run.blend"), "--truth",
                        os.path.join(paths.RIGS_OUT, f"rig_{rig}.truth.json"), "--task", os.path.join(d, "task.json"),
                        "--out", os.path.join(d, "verify"), "--label", "loop"], capture_output=True, text=True,
                       cwd=BENCH)
    if p.returncode != 0:
        print(p.stdout[-2000:], p.stderr[-3000:])
        sys.exit(1)
    M = json.load(open(os.path.join(d, "verify", "metrics.json")))
    key = KEY_METRICS.get(scenario, [])
    print(f"REFEREE {a.instance}: verdict {M['verdict']}  key {M['key_verdict']}  "
          f"(run {t1 - t0:.0f}s, verify {time.time() - t1:.0f}s)")
    for m in M["metrics"]:
        star = "*" if (m["id"] in key or m["id"] == "M13_task") else " "
        fr = m["worst_frames"]
        print(f" {star}{m['verdict']:4s} {m['id']:<17s} {str(m['value']):>10s} {('f%d-f%d' % tuple(fr)) if fr else '':>10s}"
              f"  {m['message']}")
        det = m.get("details", {})
        if m["id"] == "M11_pops" and det.get("first_events"):
            print("        events:", det["first_events"][:12])
        if m["id"] == "M1_skate":
            print("        phases:", det.get("phases"), "over2cm:", det.get("phases_over_2cm"),
                  "sliding frac:", det.get("sliding_fraction_of_contact_frames"))
        if m["id"] == "M5_zmp":
            print("        frames outside 2cm:", det.get("frames_outside_2cm"), "of", det.get("evaluated_frames"))
    if a.json:
        print(os.path.join(d, "verify", "metrics.json"))


if __name__ == "__main__":
    main()
