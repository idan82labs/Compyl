"""Write results/baseline_motion.{json,md} from the verified baseline runs (called by run_baselines.py)."""
import json
import os
import time

from common import paths
from scenarios.specs import KEY_METRICS, SCENARIOS

IDS = ["M1_skate", "M2_penetration", "M3_float", "M4_ballistic", "M5_zmp", "M7u_unilateral", "M8_grf", "M11_pops",
       "M13_task", "M14_gait_gravity", "M15_props"]
SHORT = {i: i.split("_")[0] for i in IDS}
V1 = {"PASS": "P", "WARN": "W", "FAIL": "F", "N/A": "-"}

# R3 §6 expected B0 -> B1 behaviour (paraphrased from the table; key metrics from specs.KEY_METRICS)
R3_PRED = {
    "S1_flat_walk": "B0 skate ~4.5 mm/frame, ~7 cm drift per contact at 10% stride mismatch -> M1 FAIL; B1 the same",
    "S2_turns": "B0 feet pivot-slide 10-20 cm on turns -> M1 FAIL (M12/M16 not implemented here)",
    "S3_stairs_up": "B0 penetration ramps to ~0.85 m (root at z=0) -> M2 FAIL; B1 penetration fixed, stretched legs / pops",
    "S4_stairs_down": "as S3 (B0 floats on descent); B1 ZMP behind the heels on descent",
    "S5_step_over": "B0/B1 swing foot passes through the log (depth ~ log height) -> M2 FAIL",
    "S6_sit_stand": "B0 thigh-seat penetration 2-8 cm or float; ZMP behind heels before seat contact -> M5 FAIL",
    "S7_reach_cup": "B0 hand short of the cup -> M13 FAIL (or arm hyperextension); ZMP",
    "S8_jump_down": "B0 eased arc -> M4 residual 30-100% BW FAIL; stiff landing -> implied peak GRF > 8 BW FAIL",
    "S9_push_crate": "B0 no lean -> ZMP moves ~0.22 m behind stance -> M5 FAIL; feet skate; (b) 300 kg not animated-checked",
    "S10_lunar_walk": "B0 Earth cycle on the Moon: ground must pull mid-stance (M7u FAIL); Fr ~1.2 > 1 (M14 FAIL)",
    "S11_carry_box": "B0 no counter-lean: combined CoM ~4 cm forward, ZMP margin shrinks (WARN); placement teleport/float (M15)",
    "S12_jump_up_earth": "B0 eased curve: ballistic FAIL",
    "S12_jump_up_moon": "B0 same curve as Earth: ballistic FAIL; flight time wrong by ~2.5x",
}

# Measured-vs-predicted assessment. Wording is a judgement; the numbers next to it are read from the runs.
ASSESS = {
    "S1_flat_walk": ("confirmed", "steady-state drift per contact matches the R3 estimate (see controls); the max drift and "
                     "the WARN on M8 come from the abrupt start/stop cross-fades, which R3 did not model"),
    "S2_turns": ("confirmed", "the worst contact phase is the 180 deg in-place turn (feet planted while the root yaws), "
                 "far beyond R3's 10-20 cm because the feet rotate with the pelvis through the whole turn"),
    "S3_stairs_up": ("partly wrong", "B0 as predicted (M2 reports escape depth to the nearest face, which saturates below the "
                     "0.85 m height deficit). B1 does NOT fix penetration: foot IK traces only the ankle, so toes "
                     "clip the risers; the capsule's stepped pelvis adds GRF/pop failures"),
    "S4_stairs_down": ("confirmed", "B0 floats at the landing height for the whole descent; B1 replaces float with "
                       "stepped-capsule GRF spikes"),
    "S5_step_over": ("confirmed", "swing foot passes through the log; B1 does not change it (the swing foot is not traced)"),
    "S6_sit_stand": ("confirmed", "pelvis eased above the seat with feet off the floor (float), feet through the floor "
                     "during the descent, ZMP outside"),
    "S7_reach_cup": ("confirmed", "hand stops short of the cup"),
    "S8_jump_down": ("partly wrong", "M4 confirmed (far above R3's 30-100% because the ease-out stops the body in mid-air); "
                     "the >8 BW landing GRF is NOT seen: the ease-in at the landing key brings the body to rest before "
                     "touchdown, so there is no impact to measure"),
    "S9_push_crate": ("confirmed", "ZMP and skate fail; the crate also moves without hand contact (lockstep rule)"),
    "S10_lunar_walk": ("confirmed", "unilaterality and Froude fail on the Moon as predicted (measured Fr from the "
                       "realised speed, below R3's 1.2 because of the start/stop)"),
    "S11_carry_box": ("worse than predicted", "ZMP FAILs (R3 said WARN) and the box is released 25 cm above the table "
                      "(float), with the knees driven into the stand while grabbing"),
    "S12_jump_up_earth": ("confirmed", "eased curve fails the ballistic check"),
    "S12_jump_up_moon": ("confirmed", "identical curve to Earth; the residual is ~7x larger in BW units, landing GRF "
                         "explodes because BW is 1/6"),
}


def _cell(m):
    if m is None:
        return " "
    v = V1[m["verdict"]]
    if m["verdict"] == "N/A" or m["value"] is None:
        return v
    x = m["value"]
    return f"{v} {x:.3g}" if isinstance(x, (int, float)) else v


def write_report(rows, a):
    os.makedirs(paths.RESULTS, exist_ok=True)
    s0 = a.seeds[0]
    base = [r for r in rows if r["mode"] in ("B0", "B1", "B0DEF")]
    ctrl = [r for r in rows if r["mode"] in ("HOLD", "CLIP")]
    out = {"schema": "forma-world-bench/baseline-results@1", "generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
           "verdict_rule": "metric verdicts per verifier/metrics.py; run verdict = FAIL if any applicable metric FAILs, "
                           "else WARN if any WARNs, else PASS; key_verdict = same rule over R3 §6 key metrics + M13",
           "runs": rows}

    L = ["# Baseline motion results (B0 / B1) — World-Bench T4", "",
         f"Generated {out['generated_utc']} by `run_baselines.py`. Verifier `verify_blend.py` (judge version in each metrics.json). "
         "Every number below is measured from Blender-evaluated data of the saved `.blend`; nothing is predicted.", "",
         "**Verdict rule (stated before results):** each metric is PASS/WARN/FAIL against the thresholds in `README.md`. "
         "A run's *verdict* is FAIL if any applicable metric FAILs, else WARN if any WARNs, else PASS. The *key verdict* "
         "applies the same rule to the R3 §6 key metrics of the scenario plus M13 (task). `score_r3` = product over "
         "applicable metrics of 1 / 0.9 / 0.5 for PASS / WARN / FAIL.", "",
         "Cell format: `P|W|F value` (value in the metric's unit, see README). `*` marks a key metric. `-` = not applicable.", ""]

    # --- headline table
    L += ["## 1. Scenario × verdict (rig a = Mixamo-style adult, seed %d)" % s0, "",
          "| scenario | B0 key | B0 overall | B1 key | B1 overall | key metrics failing (B0 / B1) |", "|---|---|---|---|---|---|"]
    n_b0_fail = 0
    for s in SCENARIOS:
        r = {m: next((x for x in base if x["scenario"] == s and x["rig"] == "mixamo" and x["seed"] == s0 and x["mode"] == m), None)
             for m in ("B0", "B1")}
        if not r["B0"] or r["B0"]["verdict"] == "ERROR":
            L.append(f"| {s} | ERROR | | | | |")
            continue
        km = list(dict.fromkeys(KEY_METRICS[s] + ["M13_task"]))
        kf = {m: [SHORT[k] for k in km if r[m] and r[m]["metrics"].get(k, {}).get("verdict") == "FAIL"] for m in r}
        n_b0_fail += r["B0"]["key_verdict"] == "FAIL"
        L.append(f"| {s} | {r['B0']['key_verdict']} | {r['B0']['verdict']} | {r['B1']['key_verdict']} | {r['B1']['verdict']} | "
                 f"{', '.join(kf['B0']) or '—'} / {', '.join(kf['B1']) or '—'} |")
    L += ["", f"B0 key verdict FAIL in **{n_b0_fail} / {len(SCENARIOS)}** scenarios.", ""]

    # --- full metric matrix
    L += ["## 2. Per-metric matrix (rig a, seed %d)" % s0, "",
          "| run | " + " | ".join(SHORT[i] for i in IDS) + " | score |", "|---|" + "---|" * (len(IDS) + 1)]
    for s in SCENARIOS:
        for m in ("B0", "B1"):
            r = next((x for x in base if x["scenario"] == s and x["rig"] == "mixamo" and x["seed"] == s0 and x["mode"] == m), None)
            if not r or r["verdict"] == "ERROR":
                continue
            km = KEY_METRICS[s]
            cells = [(_cell(r["metrics"].get(i)) + ("*" if i in km else "")) for i in IDS]
            L.append(f"| {s} {m} | " + " | ".join(cells) + f" | {r['score_r3']} |")
    L.append("")

    # --- predicted vs measured
    L += ["## 3. R3 §6 predictions vs measurement", "",
          "| scenario | R3 predicted (B0 -> B1) | measured key metrics B0 / B1 | assessment |", "|---|---|---|---|"]
    for s in SCENARIOS:
        rr = {m: next((x for x in base if x["scenario"] == s and x["rig"] == "mixamo" and x["seed"] == s0 and x["mode"] == m), None)
              for m in ("B0", "B1")}
        if not rr["B0"]:
            continue
        km = list(dict.fromkeys(KEY_METRICS[s] + ["M13_task"]))

        def kv(r):
            return ", ".join(f"{SHORT[k]} {_cell(r['metrics'].get(k))}" for k in km if k in r["metrics"]) if r else ""
        tag, why = ASSESS.get(s, ("", ""))
        L.append(f"| {s} | {R3_PRED.get(s, '')} | {kv(rr['B0'])} / {kv(rr['B1'])} | **{tag}**: {why} |")
    L.append("")

    # --- controls
    L += ["## 4. Verifier controls (not baselines)", "",
          "* **HOLD** — the character stands still in the idle pose for 3 s. Physically trivial: every physical metric "
          "must PASS and only M13 (task) may fail.",
          "* **CLIP** — the canned walk at its own natural speed for a whole number of cycles (no stride/speed mismatch). "
          "Separates what the canned clip itself scores from what B0's rules add.", "",
          "| run | " + " | ".join(SHORT[i] for i in IDS) + " |", "|---|" + "---|" * len(IDS)]
    for r in sorted(ctrl, key=lambda x: (x["mode"], x["scenario"])):
        if r["verdict"] == "ERROR":
            L.append(f"| {r['scenario']} {r['mode']} | ERROR |")
            continue
        L.append(f"| {r['scenario']} {r['mode']} | " + " | ".join(_cell(r["metrics"].get(i)) for i in IDS) + " |")
    hold_ok = all(all(m["verdict"] in ("PASS", "N/A") for k, m in r["metrics"].items() if k != "M13_task")
                  for r in ctrl if r["mode"] == "HOLD" and r["verdict"] != "ERROR")
    L += ["", f"HOLD passes every physical metric in every scene: **{'yes' if hold_ok else 'NO'}**.", ""]
    st = _steady_state(a)
    if st:
        L += ["Steady-state walking (frames 25–120 of S1, contact phases fully inside the window):", "",
              "| run | median drift per contact | p90 | max | ZMP margin median | frames ZMP < −2 cm |", "|---|---|---|---|---|---|"]
        for k, v in st.items():
            L.append(f"| {k} | {v['drift_med'] * 100:.1f} cm | {v['drift_p90'] * 100:.1f} cm | {v['drift_max'] * 100:.1f} cm | "
                     f"{v['zmp_med'] * 100:+.1f} cm | {v['zmp_bad'] * 100:.0f}% |")
        L += ["", "Reading: with no mismatch the canned clip plants its feet (CLIP drift ≈ 0–1 cm), so B0's per-contact drift "
              "is the stride/speed mismatch R3 predicted. The clip itself, however, does not keep the ZMP inside the support "
              "polygon for a large share of steady walking frames: **M5 on walking scenarios is not diagnostic of B0 vs B1** "
              "with this clip, and the M5 FAILs on walks must not be credited to B0's rules alone.", ""]

    # --- other rigs
    L += ["## 5. Rig styles (S1 / S3 / S6 / S8, seed %d)" % s0, "",
          "| scenario | rig | mode | role source | role map vs truth | key verdict | " + " | ".join(SHORT[i] for i in IDS) + " |",
          "|---|---|---|---|---|---|" + "---|" * len(IDS)]
    truths = {}
    for r in sorted(base, key=lambda x: (x["scenario"], x["rig"], x["mode"])):
        if r["seed"] != s0 or r["rig"] == "mixamo" or r["verdict"] == "ERROR":
            continue
        if r["rig"] not in truths:
            truths[r["rig"]] = json.load(open(os.path.join(paths.RIGS_OUT, f"rig_{r['rig']}.truth.json")))
        acc = _role_acc(r["rolemap"], truths[r["rig"]]["roles"], r["baseline"]["role_source"], r["mode"])
        L.append(f"| {r['scenario']} | {r['rig']} | {r['mode']} | {r['baseline']['role_source']} | {acc} | {r['key_verdict']} | "
                 + " | ".join(V1[r["metrics"][i]["verdict"]] if i in r["metrics"] else " " for i in IDS) + " |")
    L += ["", "B0DEF = Rigify keys written straight onto DEF bones (R3 §9.10): the rig's constraints override them, the "
          "body never moves, every physical metric passes and only M13 catches it.", ""]

    # --- seeds
    extra = sorted({r["seed"] for r in base if r["seed"] != s0})
    if extra:
        L += ["## 6. Seed robustness (rig a, seeds %s vs %d)" % (", ".join(map(str, extra)), s0), "",
              "| scenario | mode | " + " | ".join(f"seed {sd}" for sd in [s0] + extra) + " | metric verdicts identical to seed %d |" % s0,
              "|---|---|" + "---|" * (len(extra) + 2)]
        agree_all, tot = 0, 0
        for s in SCENARIOS:
            for m in ("B0", "B1"):
                rs = {sd: next((x for x in base if x["scenario"] == s and x["rig"] == "mixamo" and x["seed"] == sd and x["mode"] == m), None)
                      for sd in [s0] + extra}
                if any(v is None or v["verdict"] == "ERROR" for v in rs.values()):
                    continue
                ref = {k: v["verdict"] for k, v in rs[s0]["metrics"].items()}
                same = [sd for sd in extra if {k: v["verdict"] for k, v in rs[sd]["metrics"].items()} == ref]
                agree_all += len(same)
                tot += len(extra)
                L.append(f"| {s} | {m} | " + " | ".join(rs[sd]["key_verdict"] for sd in [s0] + extra) +
                         f" | {len(same)}/{len(extra)} |")
        L += ["", f"Identical per-metric verdict vectors: {agree_all}/{tot}.", ""]

    # --- keying
    rb = [r for r in base if r["verdict"] != "ERROR" and r["mode"] != "B0DEF"]
    rd = [r for r in base if r["verdict"] != "ERROR" and r["mode"] == "B0DEF"]
    if rb:
        pe = max(r["baseline"]["keying_readback_max_pos_err_m"] for r in rb)
        ae = max(r["baseline"]["keying_readback_max_ang_err_deg"] for r in rb)
        L += ["## 7. Keying read-back (baseline bookkeeping, not a metric)", "",
              f"B0/B1 on all rigs: max bone head position error between the intended pose and the evaluated pose "
              f"{pe * 1000:.2f} mm, max rotation error {ae:.3f} deg (the keyer itself is exact)."]
        if rd:
            pd = max(r["baseline"]["keying_readback_max_pos_err_m"] for r in rd)
            L.append(f"B0DEF (keys on Rigify DEF bones): evaluated DEF pose differs from the keyed one by up to {pd:.3f} m "
                     "-- the constraints discard the keys (R3 §9.10).")
        L.append("")

    with open(os.path.join(paths.RESULTS, "baseline_motion.json"), "w") as f:
        json.dump(out, f, indent=1)
    with open(os.path.join(paths.RESULTS, "baseline_motion.md"), "w") as f:
        f.write("\n".join(L) + "\n")
    print("report:", os.path.join(paths.RESULTS, "baseline_motion.md"), flush=True)


def _role_acc(rolemap, truth_roles, source, mode):
    ok = sum(1 for r, b in rolemap.items() if b in truth_roles.get(r, []))
    if source == "rigify" and mode != "B0DEF":
        return f"FK controls ({len(rolemap)} roles; truth lists DEF bones)"
    return f"{ok}/{len(truth_roles)}"


def _steady_state(a, lo=25, hi=120):
    """Drift per contact phase and ZMP margin during steady S1 walking, from the saved overlay data."""
    import numpy as np
    res = {}
    for m in ("CLIP", "B0", "B1"):
        d = os.path.join(paths.RUNS_OUT, f"S1_flat_walk__mixamo__s{a.seeds[0]}__{m}", "verify", "overlay.npz")
        if not os.path.exists(d):
            continue
        z = np.load(d, allow_pickle=True)
        fr = z["frames"]
        P = z["sole_pts"]
        state = z["sole_state"]
        drifts = []
        for j in range(P.shape[1]):
            c = state[:, j] > 0
            k = 0
            while k < len(c):
                if c[k]:
                    e = k
                    while e + 1 < len(c) and c[e + 1]:
                        e += 1
                    if fr[k] >= lo and fr[e] <= hi:
                        drifts.append(float(np.linalg.norm(P[e, j, :2] - P[k, j, :2])))
                    k = e + 1
                else:
                    k += 1
        zm = z["zmp_margin"][(fr >= lo) & (fr <= hi)]
        zm = zm[~np.isnan(zm)]
        if drifts and len(zm):
            res[f"S1 {m}"] = {"drift_med": float(np.median(drifts)), "drift_p90": float(np.percentile(drifts, 90)),
                              "drift_max": float(max(drifts)), "zmp_med": float(np.median(zm)), "zmp_bad": float(np.mean(zm < -0.02))}
    return res
