#!/bin/bash
# Timing + quality sweep. Writes JSON lines to out/sweep/log.jsonl
set -u
cd "$(dirname "$0")"
PY=/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python
BPYLIB=/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/lib/python3.13/site-packages/bpy/lib
O=out/sweep; mkdir -p $O; LOG=$O/log.jsonl
load() { cut -d' ' -f1 /proc/loadavg; }
for sc in cornell character; do
  for spp in 1 4 16 64 256; do
    echo "{\"load\":$(load)}" >> $LOG
    ./target/release/pt_cpu render $sc 640 360 $spp 1 $O/pt_${sc}_640_${spp} denoise >> $LOG
    LD_LIBRARY_PATH=$BPYLIB ./target/release/oidn_run $O/pt_${sc}_640_${spp} >> $LOG
    $PY blender/cycles_render.py blender/$sc 640 360 $spp 1 $O/cy_${sc}_640_${spp} 2>/dev/null | grep '^{' >> $LOG
  done
  for spp in 4 16; do
    $PY blender/cycles_render.py blender/$sc 640 360 $spp 1 $O/cyd_${sc}_640_${spp} denoise 2>/dev/null | grep '^{' >> $LOG
  done
  for spp in 4 16 64; do
    echo "{\"load\":$(load)}" >> $LOG
    ./target/release/pt_cpu render $sc 1280 720 $spp 1 $O/pt_${sc}_1280_${spp} denoise >> $LOG
    LD_LIBRARY_PATH=$BPYLIB ./target/release/oidn_run $O/pt_${sc}_1280_${spp} >> $LOG
    $PY blender/cycles_render.py blender/$sc 1280 720 $spp 1 $O/cy_${sc}_1280_${spp} 2>/dev/null | grep '^{' >> $LOG
  done
  $PY blender/cycles_render.py blender/$sc 1280 720 16 1 $O/cyd_${sc}_1280_16 denoise 2>/dev/null | grep '^{' >> $LOG
  $PY blender/cycles_render.py blender/$sc 1280 720 4 1 $O/cyd_${sc}_1280_4 denoise 2>/dev/null | grep '^{' >> $LOG
done
echo "{\"load\":$(load), \"done\":true}" >> $LOG
