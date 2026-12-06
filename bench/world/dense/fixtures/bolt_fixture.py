import json, sys, os, shutil, math
import numpy as np
src, dst, rot = sys.argv[1], sys.argv[2], sys.argv[3]
if os.path.exists(dst): shutil.rmtree(dst)
shutil.copytree(src, dst)
ib = np.fromfile(src + "/instances.bin", dtype="<u4").reshape(-1, 14)
names = [m["name"] for m in json.load(open(src + "/scene.json"))["meshes"]]
k = names.index("bolt0")
row = ib[np.nonzero(ib[:, 0] == k)[0][0]].copy()
s = 25.0
if rot == "id":
    R = np.eye(3)
else:  # the warehouse's: about x by π/2, then about z by 0.7
    a = math.pi / 2; Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    b = 0.7; Rz = np.array([[math.cos(b), -math.sin(b), 0], [math.sin(b), math.cos(b), 0], [0, 0, 1]])
    R = Rz @ Rx
M = np.zeros((3, 4), dtype=np.float32)
M[:, :3] = R * s
M[:, 3] = [1.0, -27.6, 2.2]
row[2:14] = M.astype("<f4").view("<u4").ravel()
row[1] = 7
ib2 = np.stack([ib[0], row])
ib2.tofile(dst + "/instances.bin")
dj = json.load(open(src + "/dense.json")); dj["instances"] = 2; dj["moving"] = []; dj["frames"] = 0
json.dump(dj, open(dst + "/dense.json", "w"), separators=(",", ":"))
open(dst + "/anim.bin", "wb").close()
