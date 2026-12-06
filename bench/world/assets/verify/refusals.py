#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 8 refusals: impossible asks written by the verifier. Each case runs in a fresh
session: setup statements, then the impossible statement. Correct = refused (non-zero exit,
ERR code) AND the scene unchanged (asset_scene.json identical before/after). The expected
code is noted but a different refusal code still counts as a refusal.

    FORMA_ASSET_CACHE=... python refusals.py --bin target/release/forma-world --work DIR --out refusals.json
"""
import argparse, json, os, re, shutil, subprocess

R44 = "room 4x4m h=2.7m door=s"
CASES = [
    ("sofa on a mug", [R44, "add tableware_11 as mug on floor centred"], "add sofa_6 as s on mug", "DOES_NOT_FIT"),
    ("bed in a 1.5 m room", ["room 1.5x1.5m h=2.7m"], "add bed_3 as b on floor centred", "DOES_NOT_FIT"),
    ("2.36 m cabinet under a 2.0 m ceiling", ["room 4x4m h=2.0m door=s"], "add cabinet_12 as c on floor against wall_n", "DOES_NOT_FIT"),
    ("bed in a 0.5 m high room", ["room 4x4m h=0.5m"], "add bed_3 as b on floor centred", "DOES_NOT_FIT"),
    ("on a chandelier", [R44, "add ceiling_light_5 as ch on floor centred"], "add tableware_11 as m on ch", "NO_SURFACE"),
    ("football inside a mug", [R44, "add tableware_11 as mug on floor centred"], "add sports_4 as b inside mug", "DOES_NOT_FIT"),
    ("sofa inside a bowl", [R44, "add tableware_7 as bowl on floor centred"], "add sofa_6 as s inside bowl", "DOES_NOT_FIT"),
    ("five 2 m desks on a 4 m wall", [R44, "add desk_7 as d1 on floor against wall_n", "add desk_7 as d2 on floor against wall_n"], "add desk_7 as d3 on floor against wall_n", "DOES_NOT_FIT"),
    ("row of 10 chairs on 4 m", [R44], "add chair_20 as r on floor against wall_n row=10 spacing=0.2m", "DOES_NOT_FIT"),
    ("1.5 m lamp on a low shelf", [R44, "add shelving_7 as sh on floor against wall_e"], "add lamp_4 as l on sh.shelf_1", "NO_HEADROOM"),
    ("cabinet on a side table", [R44, "add side_table_5 as t on floor centred"], "add cabinet_17 as c on t", "DOES_NOT_FIT"),
    ("rug on a coffee table", [R44, "add coffee_table_6 as t on floor centred"], "add rug_2 as r on t", "DOES_NOT_FIT"),
    ("scatter 60 mugs on a side table", [R44, "add side_table_5 as t on floor centred"], "scatter 60 tableware_11 on t as m seed=1", "NO_FREE_SPOT"),
    ("4.3 m bench in a 3 m room", ["room 3x3m h=2.7m"], "add bench_4 as b on floor centred", "DOES_NOT_FIT"),
    ("unknown target", [R44], "add tableware_11 as m on tabel", "UNKNOWN_TARGET"),
    ("facing an unknown target", [R44], "add chair_20 as c on floor facing tabel", "UNKNOWN_TARGET"),
    ("unknown wall", [R44], "add desk_7 as d on floor against wall_q", "UNKNOWN_TARGET"),
    ("unknown asset", [R44], "add unicorn_99 as u on floor centred", "UNKNOWN_ASSET"),
    ("name taken", [R44, "add chair_20 as c on floor centred"], "add chair_14 as c on floor against wall_n", "NAME_TAKEN"),
    ("inside a closed cabinet", [R44, "add cabinet_11 as c on floor against wall_n"], "add tableware_11 as m inside c", "NOT_A_CONTAINER"),
    ("desk across the only door", ["room 1.2x3m h=2.7m door=s:0:0.9"], "add desk_7 as d on floor against wall_s", "DOES_NOT_FIT"),
    ("on a ball", [R44, "add sports_4 as ball on floor centred"], "add tableware_11 as m on ball", "NO_SURFACE"),
]


def run(binary, session, text):
    p = subprocess.run([binary, "world", text, "--session", session], capture_output=True, text=True)
    return p.returncode, p.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--work", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = []
    for i, (label, setup, stmt, want) in enumerate(CASES):
        s = os.path.join(a.work, f"r{i:02d}")
        shutil.rmtree(s, ignore_errors=True)
        setup_ok = all(run(a.bin, s, x)[0] == 0 for x in setup)
        p = os.path.join(s, "asset_scene.json")
        before = open(p).read() if os.path.exists(p) else None
        code, txt = run(a.bin, s, stmt)
        after = open(p).read() if os.path.exists(p) else None
        m = re.search(r"ERR (\w+)", txt)
        got = m.group(1) if m else None
        out.append({"case": label, "setup_ok": setup_ok, "statement": stmt, "expected": want, "got": got,
                    "refused": code != 0 and got is not None, "unchanged": before == after,
                    "correct": code != 0 and got is not None and before == after,
                    "reply": " | ".join(l.strip() for l in txt.strip().splitlines()[1:3])})
        print(json.dumps(out[-1])[:260], flush=True)
    json.dump(out, open(a.out, "w"), indent=1)
    print("refused & unchanged:", sum(x["correct"] for x in out), "/", len(out),
          "| expected code:", sum(x["got"] == x["expected"] for x in out))


if __name__ == "__main__":
    main()
