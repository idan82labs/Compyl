"""Copy a dense-bench export and remove coincident/touching faces of the warehouse bins:
  --lift: every bin instance moved up 1 mm (bin bottom no longer coincident with the shelf top);
  --gap:  inside the bin mesh, wall boxes moved up 1 mm (no longer touching the bin floor).
usage: separate_contacts.py <src_export> <dst_export> [--lift] [--gap]"""
import json
import shutil
import sys

import numpy as np

src, dst = sys.argv[1], sys.argv[2]
shutil.copytree(src, dst, dirs_exist_ok=True)
meta = json.load(open(f"{dst}/scene.json"))
k_bin = [m["name"] for m in meta["meshes"]].index("bin")
if "--lift" in sys.argv:
    ib = np.fromfile(f"{dst}/instances.bin", dtype="<u4").reshape(-1, 14).copy()
    m = ib[:, 2:14].view("<f4").reshape(-1, 3, 4)
    sel = ib[:, 0] == k_bin
    # translation z += 1 mm (row 2, column 3)
    m[sel, 2, 3] += np.float32(0.001)
    ib.tofile(f"{dst}/instances.bin")
    print("lifted", int(sel.sum()), "bins")
if "--gap" in sys.argv:
    raw = bytearray(open(f"{dst}/scene.bin", "rb").read())
    mm = meta["meshes"][k_bin]
    v = np.frombuffer(raw, "<f4", mm["nverts"] * 3, mm["pos_off"]).reshape(-1, 3).copy()
    walls = v[:, 2] > 0.005  # every vertex above the floor slab (z ∈ [0, 0.01]) belongs to a wall
    v[walls & (np.abs(v[:, 2] - 0.01) < 1e-6), 2] = 0.011
    raw[mm["pos_off"]:mm["pos_off"] + v.nbytes] = v.astype("<f4").tobytes()
    open(f"{dst}/scene.bin", "wb").write(bytes(raw))
    print("gap: moved", int((np.abs(v[:, 2] - 0.011) < 1e-6).sum()), "wall-bottom vertices")
