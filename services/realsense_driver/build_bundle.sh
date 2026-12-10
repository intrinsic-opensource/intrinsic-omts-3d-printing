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

# Packages the driver image (build_image.sh) as a service bundle,
# realsense_driver.bundle.tar, with inbuild from the repo's intrinsic-core.
# The manifest and default config are the PR's, and the descriptor set the
# image's build wrote: all three are taken from the image (README.md).
#
#   services/realsense_driver/build_bundle.sh [output dir]

set -o errexit -o nounset -o pipefail

DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd -- "${DIR}/../.." && pwd)
IMAGE="${IMAGE:-localhost/realsense_driver:latest}"
OUT=$(realpath -m "${1:-${XDG_CACHE_HOME:-${HOME}/.cache}/omts/realsense_driver}")
NAME=realsense_driver

mkdir -p "${OUT}"
work=$(mktemp -d)
container=""
cleanup() {
  [[ -n "${container}" ]] && podman rm -f "${container}" >/dev/null
  rm -rf "${work}"
}
trap cleanup EXIT

echo "exporting ${IMAGE}"
podman save --format docker-archive --output "${work}/${NAME}.tar" "${IMAGE}"

container=$(podman create "${IMAGE}")
podman cp "${container}:/ws/protos/flowstate/${NAME}.manifest.textproto" "${work}/"
podman cp "${container}:/ws/protos/flowstate/${NAME}_default_config.textproto" "${work}/"
podman cp \
  "${container}:/opt/ros/overlay/share/flowstate_realsense/${NAME}_protos.desc" \
  "${work}/"

cd "${REPO}"
bazel run @intrinsic-core//intrinsic_sdk/intrinsic/tools/inbuild -- \
  service bundle \
  --manifest "${work}/${NAME}.manifest.textproto" \
  --default_config "${work}/${NAME}_default_config.textproto" \
  --file_descriptor_set "${work}/${NAME}_protos.desc" \
  --oci_image "${work}/${NAME}.tar" \
  --output "${OUT}/${NAME}.bundle.tar"
echo "wrote ${OUT}/${NAME}.bundle.tar"
