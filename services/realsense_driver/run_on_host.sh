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
# would: host network, privileged, /dev/bus/usb, and the runtime config the
# cluster writes to /etc/intrinsic/runtime_config.pb (here made in the
# container from SERIALS). Stop any other RealSense driver first: only one
# process can own the camera. Ctrl-C stops it.
#
#   SERIALS="<your D415 serial>" services/realsense_driver/run_on_host.sh
#   ZENOH_ENDPOINT=tcp/127.0.0.1:7447 services/realsense_driver/run_on_host.sh

set -o errexit -o nounset -o pipefail

IMAGE="${IMAGE:-localhost/realsense_driver:latest}"
SERIALS="${SERIALS:-}"
ZENOH_ENDPOINT="${ZENOH_ENDPOINT:-tcp/localhost:17447}"

serials=""
for serial in ${SERIALS}; do
  serials+="serials: \"${serial}\" "
done

tty=()
if [[ -t 0 ]]; then
  tty=(--interactive --tty)
fi

exec podman run --rm "${tty[@]}" \
  --name realsense_driver \
  --network host \
  --privileged \
  --volume /dev/bus/usb:/dev/bus/usb \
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
