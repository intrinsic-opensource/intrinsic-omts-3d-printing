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

# Builds the RealSense driver image (README.md), with podman or docker.
#
#   services/realsense_driver/build_image.sh [extra build args]
#
# Environment:
#   CONTAINER_ENGINE  podman or docker (default: podman if installed, else docker)
#   PLATFORM          e.g. linux/arm64 (default: the engine's, this host's);
#                     cross-building needs emulation (README.md, "Architectures")
#   DRIVERS_MIRROR    a directory with drivers.bundle or drivers.tar.gz, used
#                     if the pinned drivers commit cannot be fetched
#   IMAGE             the :latest tag (default localhost/realsense_driver:latest);
#                     a second tag, <drivers commit>-<hash of the Dockerfile,
#                     fetch_sources.sh and the patches>, is added, and printed

set -o errexit -o nounset -o pipefail

DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd -- "${DIR}/../.." && pwd)
IMAGE="${IMAGE:-localhost/realsense_driver:latest}"

# The container engine: CONTAINER_ENGINE=podman|docker, else podman if
# installed, else docker.
if [[ -n "${CONTAINER_ENGINE:-}" ]]; then
  ENGINE="${CONTAINER_ENGINE}"
elif command -v podman >/dev/null 2>&1; then
  ENGINE=podman
else
  ENGINE=docker
fi

INTRINSIC_CORE_COMMIT=$(sed -n \
  's/^INTRINSIC_CORE_COMMIT = "\([0-9a-f]*\)"$/\1/p' "${REPO}/MODULE.bazel")
if [[ -z "${INTRINSIC_CORE_COMMIT}" ]]; then
  echo "INTRINSIC_CORE_COMMIT not found in MODULE.bazel" >&2
  exit 1
fi

# The second tag names the inputs: the pinned drivers commit and a hash of the
# Dockerfile, scripts and patches (not of the README or the other scripts).
drivers_commit=$(sed -n 's/^ARG DRIVERS_COMMIT=\([0-9a-f]*\)$/\1/p' "${DIR}/Dockerfile")
inputs=$(cd "${DIR}" && cat Dockerfile fetch_sources.sh patches/* | sha256sum | cut -c1-8)
# Strip a tag only from the last path component: a registry port
# (localhost:5000/name) is not a tag.
repo="${IMAGE}"
if [[ "${IMAGE}" == *@* ]]; then
  echo "IMAGE=${IMAGE}: a digest reference cannot be tagged; use name[:tag]" >&2
  exit 2
fi
if [[ "${IMAGE##*/}" == *:* ]]; then
  repo="${IMAGE%:*}"
fi
tag="${repo}:${drivers_commit:0:7}-${inputs}"

args=()
if [[ -n "${PLATFORM:-}" ]]; then
  args+=(--platform "${PLATFORM}")
fi
if [[ -n "${DRIVERS_MIRROR:-}" ]]; then
  args+=(--build-context "drivers_mirror=$(realpath "${DRIVERS_MIRROR}")")
fi

"${ENGINE}" build \
  --build-arg "INTRINSIC_CORE_COMMIT=${INTRINSIC_CORE_COMMIT}" \
  --tag "${IMAGE}" \
  --tag "${tag}" \
  "${args[@]}" \
  "$@" \
  "${DIR}"
echo "built ${IMAGE} and ${tag} with ${ENGINE}"
