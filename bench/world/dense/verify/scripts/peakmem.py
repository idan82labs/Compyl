#!/usr/bin/env python3
"""Run a command and report its peak resident memory as the kernel accounts it
(getrusage(RUSAGE_CHILDREN).ru_maxrss after wait), plus a 20 ms poll of VmRSS/VmHWM from
/proc as a cross-check. Independent of the measured program's own reporting.

usage: peakmem.py <cmd> [args...]   (stdout/stderr of the command pass through)
"""
import resource
import subprocess
import sys
import time

p = subprocess.Popen(sys.argv[1:])
peak_poll = 0
hwm = 0
while p.poll() is None:
    try:
        with open(f"/proc/{p.pid}/status") as f:
            for line in f:
                if line.startswith("VmRSS"):
                    peak_poll = max(peak_poll, int(line.split()[1]))
                elif line.startswith("VmHWM"):
                    hwm = max(hwm, int(line.split()[1]))
    except OSError:
        pass
    time.sleep(0.02)
ru = resource.getrusage(resource.RUSAGE_CHILDREN)
print(
    f"PEAKMEM exit={p.returncode} ru_maxrss={ru.ru_maxrss / 1024:.1f} MB "
    f"polled_VmRSS_max={peak_poll / 1024:.1f} MB last_VmHWM={hwm / 1024:.1f} MB "
    f"user={ru.ru_utime:.2f}s sys={ru.ru_stime:.2f}s",
    file=sys.stderr,
)
sys.exit(p.returncode)
