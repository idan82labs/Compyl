"""Batch driver for `exec_wbto.py`: every clip unprojected (`<stem>_ref`) and projected
(`<stem>`), same controller, then the two fixes separately (simulator-consistent feed-forward;
ID-based tracker), and the table per flight band.

Usage: exec_wbto_batch.py --dir D [--stems a,b,...] [--hz 10] [--jobs 2] [--out table.json]

Stems default to every `<stem>.json` in D that has a `<stem>_ref.json` beside it. Results of
single runs go to D/exec/<stem>__<variant>.json (reused when present, delete to rerun).
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent

# (name, which labels, --ff, --ctrl)
VARIANTS = [
    ("unprojected", "ref", "labels", "pd"),
    ("projected", "proj", "labels", "pd"),
    ("projected+simff", "proj", "sim", "pd"),
    ("projected+idtrack", "proj", "labels", "id"),
    ("unprojected+simff", "ref", "sim", "pd"),
    ("unprojected+idtrack", "ref", "labels", "id"),
]


def run(d: Path, stem: str, var, hz: float):
    name, which, ff, ctrl = var
    s = f"{stem}_ref" if which == "ref" else stem
    out = d / "exec" / f"{stem}__{name}.json"
    if out.exists():
        return stem, name, json.loads(out.read_text())
    out.parent.mkdir(exist_ok=True)
    cmd = [sys.executable, str(HERE / "exec_wbto.py"), "--dir", str(d), "--stem", s, "--hz", str(hz),
           "--ff", ff, "--ctrl", ctrl, "--out", str(out)]
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode != 0:
        return stem, name, {"error": p.stderr[-2000:]}
    return stem, name, json.loads(out.read_text())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--stems")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--out")
    a = ap.parse_args()
    d = Path(a.dir)
    if a.stems:
        stems = a.stems.split(",")
    else:
        stems = sorted(p.stem for p in d.glob("*.json")
                       if not p.stem.endswith("_ref") and (d / f"{p.stem}_ref.json").exists()
                       and "." not in p.stem)
    jobs = [(s, v) for s in stems for v in VARIANTS]
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        res = list(ex.map(lambda j: run(d, j[0], j[1], a.hz), jobs))
    rows = {}
    for stem, name, r in res:
        rows.setdefault(stem, {})[name] = r
    table = []
    for stem in stems:
        r = rows[stem]
        ref = r.get("unprojected", {})
        rec = {"stem": stem, "flight_s": ref.get("longest_flight_s"), "band": ref.get("flight_bucket"),
               "clip_s": ref.get("clip_s")}
        for name, *_ in VARIANTS:
            x = r.get(name, {})
            if "error" in x:
                rec[name] = {"error": x["error"][-300:]}
                continue
            ttf = x.get("band_time_to_failure_s")
            rec[name] = {
                "survives": x.get("band_success"),
                "ttf_s": ttf if ttf is not None else x.get("clip_s"),
                "mpjpe_mm": x.get("mpjpe_mm_until_failure"),
                "first_event": x.get("first_event"),
                "flight_bucket": x.get("flight_bucket"),
            }
        table.append(rec)
    by_band = {}
    for rec in table:
        b = by_band.setdefault(rec["band"], {})
        for name, *_ in VARIANTS:
            x = rec.get(name, {})
            if "ttf_s" not in x:
                continue
            e = b.setdefault(name, {"clips": 0, "survive": 0, "ttf_sum": 0.0, "clip_s_sum": 0.0})
            e["clips"] += 1
            e["survive"] += int(bool(x["survives"]))
            e["ttf_sum"] += float(x["ttf_s"] or 0.0)
            e["clip_s_sum"] += float(rec["clip_s"] or 0.0)
    for b in by_band.values():
        for e in b.values():
            e["mean_ttf_s"] = e["ttf_sum"] / max(e["clips"], 1)
            e["ttf_fraction_of_clip"] = e["ttf_sum"] / max(e["clip_s_sum"], 1e-9)
    out = {"hz": a.hz, "clips": table, "by_flight_band": by_band}
    path = Path(a.out) if a.out else d / "exec" / "table.json"
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(out, indent=1))
    for rec in table:
        cells = []
        for name, *_ in VARIANTS:
            x = rec.get(name, {})
            if "ttf_s" in x:
                cells.append(f"{name} {'OK' if x['survives'] else 'ttf'} {x['ttf_s']:.2f}")
            else:
                cells.append(f"{name} ERR")
        print(f"{rec['stem']:<28} {rec['band']:<9} {rec['clip_s']:.2f}s | " + " | ".join(cells))
    for band, b in by_band.items():
        print(band, {k: (v["survive"], v["clips"], round(v["mean_ttf_s"], 2), round(v["ttf_fraction_of_clip"], 2))
                     for k, v in b.items()})


if __name__ == "__main__":
    main()
