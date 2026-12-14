#!/bin/sh
# Runs a heavy command (FreeCAD, gmsh, ccx, PrusaSlicer, Blender) in its own
# memory-capped cgroup, so that if it runs away only IT is killed and not the
# terminal, the desktop or the other sessions (a 48.8 GB ccx/gmsh run made
# systemd-oomd kill this session's terminal on 2026-12-08 10:23).
#   MEM=20G (hard cap, default)  MEMHIGH=16G (throttle above this)  CPUS=800 (percent)
#   safe_run.sh ccx -i model
exec systemd-run --user --scope -q \
  -p MemoryMax="${MEM:-20G}" -p MemoryHigh="${MEMHIGH:-16G}" \
  -p MemorySwapMax=0 -p CPUQuota="${CPUS:-800}%" -- "$@"
