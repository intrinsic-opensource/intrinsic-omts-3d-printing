#!/bin/sh
# Runs the mount contact cases one after another (each ~15-20 GB RAM).
# Usage (from cad/D_final/fem): sh scripts/queue_mount.sh "<d1> <mesh> <headrun> <case>" ...
for job in "$@"; do
  set -- $job
  suf="_$4"; [ "$1" != seated ] && suf="_$4"
  log=runs/mount_$1_$2$suf.txt
  D_CCX_NPROC_EQ=${NPROC:-12} OMP_NUM_THREADS=${NPROC:-12} python3 -I -u scripts/run_mount.py $1 $2 $3 $4 $suf > $log 2>&1
  python3 -I scripts/post_mount.py $1 $2 $suf >> $log 2>&1
done
