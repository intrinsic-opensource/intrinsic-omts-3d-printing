#!/bin/bash
# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Simulation demo (real-printer behavior is unverified): deploy the reBot cell
# laid out as the real one (--//models/printer:layout=real_cell: the printer
# beside the arm where the real one stands, its mockup bed, the safe-box
# collisions and the real arm's home turned left) with a passive door hinge,
# then run the door-opening behavior tree (tools/printer/open_door_bt:
# installed skills, parameters in the door section of
# configs/rebot/app_config.yaml, whose look poses are for this layout): look
# at the marker, find the printer, grab the turning bar of the blue-green
# handle (design G) and pull the door open along its arc to its 90 deg stop
# (pull only: the arm never pushes the bar towards the printer and never lifts
# it), let go and go home. sync_door streams Gazebo's door angle into the
# belief world meanwhile. This is the rehearsal of the real arm's door opening
# (research/REAL_ARM_DOOR.md).
#
#   tools/printer/demo_open_door.sh [target_deg]     (default 90, in (0, 90])
#
# The tree falls back to a 60 deg swing when the target cannot be planned.
# Needs the gz CLI and kubectl.
# Env: ADDRESS (default localhost:17080), GZ_PARTITION (intrinsic_sim), GZ_IP
# (10.42.0.1), TOL_DEG (2, in [0, 20]: how far below the target still counts
# as reached; open_door_bt's --reach_tol_deg, and this script's own Gazebo
# check), STOP_AFTER (swing; or locate, approach: open_door_bt's --stop_after,
# the tree stops there and goes home, and the door's angle is only reported),
# NO_GUI=1 (do not start a Gazebo GUI).
#
# Exit code: 2 when the target, TOL_DEG or STOP_AFTER is invalid (checked
# before the deploy); open_door_bt's when it fails (1 tree failed, 3 door
# below the target, 4 refused: the door was not closed or Gazebo unreadable, 6
# its setup failed before anything moved); 1 when the deploy, build or
# simulation reset fails; 5 when Gazebo's last door angle is below the target
# minus TOL_DEG (or was not recorded) after a full swing; else 0.
#
# Watch it in the Gazebo GUI (research/REBOT_OMTS_APP.md, "Look through the
# camera"). The last lines are the belief door angle, the door angle read from
# Gazebo and how far the printer base moved.
set -euo pipefail
cd "$(dirname "$0")/../.."
TARGET=${1:-90}
TOL_DEG=${TOL_DEG:-2}
STOP_AFTER=${STOP_AFTER:-swing}
case "$STOP_AFTER" in
  locate | approach | swing) ;;
  *)
    echo "STOP_AFTER must be locate, approach or swing; got '$STOP_AFTER'." >&2
    exit 2
    ;;
esac
# Checked before the slow deploy.
if ! awk -v t="$TARGET" -v d="$TOL_DEG" 'BEGIN {
    ok = t ~ /^[0-9]+(\.[0-9]+)?$/ && t > 0 && t <= 90
    exit !(ok && d ~ /^[0-9]+(\.[0-9]+)?$/ && d <= 20) }'; then
  echo "target_deg must be a number in (0, 90] and TOL_DEG in [0, 20];" \
    "got '$TARGET', '$TOL_DEG'." >&2
  exit 2
fi
A=--address=${ADDRESS:-localhost:17080}
TMP=$(mktemp -d)
echo ">>> Logs and pose recording: $TMP"
SYNC=""
REC=""
trap 'kill ${SYNC:+"$SYNC"} ${REC:+"$REC"} 2>/dev/null || true' EXIT

# The deploy puts the printer at the real cell's layout with the door closed
# in the belief world; Gazebo keeps its previous state until it is reset, so
# the reset below syncs it.
bazel run //:rebot_solution -c opt --//models/printer:door=closed \
  --//models/printer:hinge=passive --//models/printer:layout=real_cell \
  --//models/printer:bed=mockup --//models/printer:collision=safe_box \
  -- "$A" >"$TMP/deploy.log" 2>&1 \
  || { tail -20 "$TMP/deploy.log"; exit 1; }
bazel build //tools/printer:open_door_bt //tools/printer:sync_door \
  //tools/printer:control_door //research/tools:door_angle \
  //tools/world:apply_scene_updates \
  >/dev/null
# apply_scene_updates exits 0 even when the reset fails, so look for its
# success line.
bazel-bin/tools/world/apply_scene_updates "$A" --reset_sim \
  --files configs/rebot/printer_real_cell.updates.pbtxt \
  configs/rebot/real_arm/named_configurations.updates.pbtxt \
  configs/rebot/printer_door_closed.updates.pbtxt 2>&1 | tee "$TMP/reset.log"
if ! grep -q "Simulation reset successfully executed" "$TMP/reset.log"; then
  echo "[!] The simulation reset failed (see above); stopping." >&2
  exit 1
fi

# After the deploy: a deploy may restart the Gazebo pod and change its IP.
export GZ_PARTITION=${GZ_PARTITION:-intrinsic_sim} GZ_IP=${GZ_IP:-10.42.0.1}
GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 \
  -o jsonpath='{.status.podIP}')
export GZ_RELAY

# A Gazebo GUI that was open during the reset mis-draws the model, so start a
# fresh one. Only the GUI this script started last time is closed (its process
# group, from the pid file); other GUIs are left alone with a warning. The pid
# may have been reused since, so its group is killed only if that pid still
# runs `gz sim -g` (gz is a Ruby script: "ruby /usr/bin/gz sim -g") and leads
# its own process group, as the setsid below made it.
if [ "${NO_GUI:-0}" != 1 ] && [ -n "${DISPLAY:-}" ]; then
  PIDFILE=${XDG_RUNTIME_DIR:-/tmp}/omts_demo_gz_gui.pid
  OLD=$(cat "$PIDFILE" 2>/dev/null || true)
  if [[ "$OLD" =~ ^[0-9]+$ ]] \
    && tr '\0' ' ' 2>/dev/null <"/proc/$OLD/cmdline" \
    | grep -Eq '(^|[ /])gz sim -g( |$)' \
    && [ "$(ps -o pgid= -p "$OLD" 2>/dev/null | tr -d ' ')" = "$OLD" ]; then
    kill -- "-$OLD" 2>/dev/null || true
    sleep 1
  fi
  if pgrep -f gz-sim-gui-client >/dev/null; then
    echo "[-] Another Gazebo GUI is open; it may mis-draw after the reset." \
      "Close and reopen it." >&2
  fi
  setsid nohup gz sim -g >"$TMP/gui.log" 2>&1 &
  echo $! >"$PIDFILE"
  echo ">>> Gazebo GUI started (fresh scene)."
  sleep 8
fi

gz topic -e -t /world/default/pose/info --json-output >"$TMP/poses.jsonl" &
REC=$!
bazel-bin/tools/printer/sync_door "$A" >"$TMP/sync.log" 2>&1 &
SYNC=$!
rc=0
bazel-bin/tools/printer/open_door_bt "$A" --target_deg="$TARGET" \
  --reach_tol_deg="$TOL_DEG" --stop_after="$STOP_AFTER" || rc=$?
sleep 3
kill "$SYNC" 2>/dev/null || true
sleep 1
kill "$REC" 2>/dev/null || true
echo "open_door_bt exit code: $rc"
echo "sync_door's last belief writes (from Gazebo):"
tail -2 "$TMP/sync.log"
bazel-bin/tools/printer/control_door "$A" --action=status \
  | grep 'Belief door angle' || true
echo "Gazebo, from the start of the pull to its end:"
bazel-bin/research/tools/door_angle "$TMP/poses.jsonl" --every 100000 \
  | tee "$TMP/door_angle.txt" | tail -2 || true
LAST=$(sed -n 's/.*last theta \([0-9.-]*\) deg.*/\1/p' "$TMP/door_angle.txt")
if [ "$rc" -eq 0 ] && [ "$STOP_AFTER" = swing ]; then
  if [ -z "$LAST" ]; then
    echo "[!] No Gazebo door angle recorded." >&2
    rc=5
  elif awk -v l="$LAST" -v t="$TARGET" -v d="$TOL_DEG" \
    'BEGIN { exit !(l < t - d) }'; then
    echo "[!] Gazebo's door stopped at $LAST deg, below the target $TARGET" \
      "deg (tolerance $TOL_DEG)." >&2
    rc=5
  fi
fi
exit "$rc"
