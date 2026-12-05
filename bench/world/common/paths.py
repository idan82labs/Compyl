"""Filesystem layout. Generated (non-curated) outputs go to the scratch root, never into git."""
import os
import sys

BENCH = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = os.environ.get(
    "WB_PYTHON", "/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python"
)
SCRATCH = os.environ.get("WB_SCRATCH", "/tmp/claude-0/s/929233847937/scratchpad/work/verify")
RIGS_OUT = os.path.join(SCRATCH, "rigs")
SCEN_OUT = os.path.join(SCRATCH, "scenarios")
RUNS_OUT = os.path.join(SCRATCH, "runs")
EVID_OUT = os.path.join(SCRATCH, "evidence")
RESULTS = os.path.join(BENCH, "results")
EVIDENCE = os.path.join(BENCH, "evidence")


def ensure_path():
    if BENCH not in sys.path:
        sys.path.insert(0, BENCH)


def mkdir(p):
    os.makedirs(p, exist_ok=True)
    return p
