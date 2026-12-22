#!/usr/bin/env bash
# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Shows the belief world and Gazebo's at the same time, on this machine.
#
# One Gazebo GUI window (`gz sim -g`) on the cluster's simulation shows
# Gazebo's models; //tools/world:compare_worlds draws every belief object into
# it as a magenta ghost (name, axis triad, and the box of a known test part)
# and prints, every second, a table of belief vs Gazebo: which objects each
# world has and how far apart they are (mm, deg, joints). An object spawned in
# belief appears as a ghost within a second; one deleted from belief loses its
# ghost while Gazebo's model stays. Read-only: changes neither world.
#
#   tools/world/view_worlds.sh            # GUI + ghosts + table
#   tools/world/view_worlds.sh --no_gui   # table only (and ghosts in a GUI
#                                         # that is already open)
# Environment: ADDRESS (default localhost:17080), PERIOD (default 1 s).
# Ctrl-C stops the table and closes the GUI this script opened.
set -euo pipefail
cd "$(dirname "$0")/../.."

GUI=1
[[ "${1:-}" == "--no_gui" ]] && GUI=0
ADDRESS=${ADDRESS:-localhost:17080}
PERIOD=${PERIOD:-1}

export GZ_PARTITION=${GZ_PARTITION:-intrinsic_sim} GZ_IP=${GZ_IP:-10.42.0.1}
if [[ -z "${GZ_RELAY:-}" ]]; then
  GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 \
    -o jsonpath='{.status.podIP}')
fi
export GZ_RELAY
if [[ -z "$GZ_RELAY" ]]; then
  echo "[!] Cannot find the Gazebo simulator pod (set GZ_RELAY)." >&2
  exit 1
fi

bazel build //tools/world:compare_worlds >/dev/null

GUI_PID=""
trap '[[ -n "$GUI_PID" ]] && kill "$GUI_PID" 2>/dev/null || true' EXIT
if [[ $GUI -eq 1 ]]; then
  gz sim -g >/tmp/view_worlds_gui.$$.log 2>&1 &
  GUI_PID=$!
  echo ">>> Gazebo GUI started (pid $GUI_PID); waiting for it to answer..."
  for _ in $(seq 1 60); do
    gz service -l 2>/dev/null | grep -qx /marker_array && break
    sleep 1
  done
fi

bazel-bin/tools/world/compare_worlds --address="$ADDRESS" --markers \
  --watch "$PERIOD"
