#!/usr/bin/env bash
# Build the MuJoCo C-API timing tool against the libmujoco shipped in the oracle venv's wheel.
#   bench/world/collide/build_timing.sh VENV OUT
set -euo pipefail
VENV=${1:?usage: build_timing.sh VENV OUT}
OUT=${2:?usage: build_timing.sh VENV OUT}
PKG=$("$VENV/bin/python" -I -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
gcc -O2 -o "$OUT" "$(dirname "$0")/timing.c" -I"$PKG/include" "$PKG/libmujoco.so.4.1.0" -Wl,-rpath,"$PKG" -lm
