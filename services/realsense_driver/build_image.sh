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

# Builds the RealSense driver image with podman (README.md).
#
#   services/realsense_driver/build_image.sh [extra podman build args]

set -o errexit -o nounset -o pipefail

DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd -- "${DIR}/../.." && pwd)
IMAGE="${IMAGE:-localhost/realsense_driver:latest}"

INTRINSIC_CORE_COMMIT=$(sed -n \
  's/^INTRINSIC_CORE_COMMIT = "\([0-9a-f]*\)"$/\1/p' "${REPO}/MODULE.bazel")
if [[ -z "${INTRINSIC_CORE_COMMIT}" ]]; then
  echo "INTRINSIC_CORE_COMMIT not found in MODULE.bazel" >&2
  exit 1
fi

podman build \
  --build-arg "INTRINSIC_CORE_COMMIT=${INTRINSIC_CORE_COMMIT}" \
  --tag "${IMAGE}" \
  "$@" \
  "${DIR}"
echo "built ${IMAGE}"
