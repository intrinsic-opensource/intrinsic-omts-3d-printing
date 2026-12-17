#!/usr/bin/env bash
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

# Runs the driver image on this host, outside the cluster, as the cluster
# would: host network, privileged (which gives it the host's /dev, including
# /dev/bus/usb), and the runtime config the cluster writes to
# /etc/intrinsic/runtime_config.pb (here made in the container from SERIALS).
# Stop any other RealSense driver first: only one process can own the camera.
# Ctrl-C stops it.
#
#   SERIALS="<your D415 serial>" services/realsense_driver/run_on_host.sh
#   ZENOH_ENDPOINT=tcp/127.0.0.1:7447 services/realsense_driver/run_on_host.sh
#
# Environment: SERIALS (space separated, each [A-Za-z0-9_-]+), ZENOH_ENDPOINT
# (tcp/<host or IPv4>:<port>, default tcp/localhost:17447), IMAGE, and
# CONTAINER_ENGINE (podman or docker: podman if installed, else docker).

set -o errexit -o nounset -o pipefail

IMAGE="${IMAGE:-localhost/realsense_driver:latest}"
SERIALS="${SERIALS:-}"
ZENOH_ENDPOINT="${ZENOH_ENDPOINT:-tcp/localhost:17447}"

# The container engine: CONTAINER_ENGINE=podman|docker, else podman if
# installed, else docker.
if [[ -n "${CONTAINER_ENGINE:-}" ]]; then
  ENGINE="${CONTAINER_ENGINE}"
elif command -v podman >/dev/null 2>&1; then
  ENGINE=podman
else
  ENGINE=docker
fi

# Both end up inside a text proto and a JSON5 value: only plain characters.
# Split without globbing: SERIALS='*' must not expand to file names.
read -r -a serial_list <<< "${SERIALS//$'\n'/ }"
serials=""
for serial in "${serial_list[@]+"${serial_list[@]}"}"; do
  if [[ ! "${serial}" =~ ^[A-Za-z0-9_-]+$ ]]; then
    echo "SERIALS: '${serial}' is not a serial number ([A-Za-z0-9_-]+)" >&2
    exit 2
  fi
  serials+="serials: \"${serial}\" "
done
if [[ ! "${ZENOH_ENDPOINT}" =~ ^(tcp|udp)/[A-Za-z0-9._-]+:[0-9]{1,5}$ ]]; then
  echo "ZENOH_ENDPOINT: '${ZENOH_ENDPOINT}' is not tcp/<host>:<port>" >&2
  exit 2
fi

tty=()
if [[ -t 0 ]]; then
  tty=(--interactive --tty)
fi

exec "${ENGINE}" run --rm "${tty[@]}" \
  --name realsense_driver \
  --network host \
  --privileged \
  --env "ZENOH_CONFIG_OVERRIDE=connect/endpoints=[\"${ZENOH_ENDPOINT}\"]" \
  --env "CONFIG_TEXT=name: \"realsense_driver\" config { [type.googleapis.com/realsense_driver.RealSenseDriverConfig] { ${serials}} }" \
  "${IMAGE}" \
  bash -c 'mkdir -p /etc/intrinsic \
    && printf "%s\n" "${CONFIG_TEXT}" \
    | protoc --encode=intrinsic_proto.config.RuntimeContext -I/ws/protos \
        intrinsic/resources/proto/runtime_context.proto \
        flowstate/realsense_driver_config.proto \
      > /etc/intrinsic/runtime_config.pb \
    && exec /opt/ros/overlay/lib/flowstate_realsense/flowstate_service'
