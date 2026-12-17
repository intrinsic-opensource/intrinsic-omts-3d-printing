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
# realsense_driver.bundle.tar, with inbuild built by bazel from the repo's
# intrinsic-core (so it needs Bazel, and network on the first run). The
# manifest and default config are the PR's, and the descriptor set the image's
# build wrote: all three are taken from the image (README.md). Writes
# <bundle>.sha256 next to the bundle and prints it.
#
#   services/realsense_driver/build_bundle.sh [output dir]
#
# Environment: CONTAINER_ENGINE (podman or docker, as build_image.sh), IMAGE
# (default localhost/realsense_driver:latest), BAZEL (default "bazel"; words
# are split, e.g. BAZEL="systemd-run --user --scope -q bazel").
# Disk: the image is exported (about 0.9 GB with docker, about 3 GB with podman) next to the output, then copied into
# the bundle, so twice that is needed until the export is deleted.

set -o errexit -o nounset -o pipefail

DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd -- "${DIR}/../.." && pwd)
IMAGE="${IMAGE:-localhost/realsense_driver:latest}"
if [[ -z "${1:-}" && -z "${XDG_CACHE_HOME:-}" && -z "${HOME:-}" ]]; then
  echo "none of the output dir argument, XDG_CACHE_HOME and HOME is set" >&2
  exit 1
fi
OUT=$(realpath -m "${1:-${XDG_CACHE_HOME:-${HOME}/.cache}/omts/realsense_driver}")
NAME=realsense_driver
read -r -a BAZEL <<< "${BAZEL:-bazel}"

# The container engine: CONTAINER_ENGINE=podman|docker, else podman if
# installed, else docker.
if [[ -n "${CONTAINER_ENGINE:-}" ]]; then
  ENGINE="${CONTAINER_ENGINE}"
elif command -v podman >/dev/null 2>&1; then
  ENGINE=podman
else
  ENGINE=docker
fi

mkdir -p "${OUT}"
# Under the output directory, not /tmp (which may be a small tmpfs).
work=$(mktemp -d "${OUT}/.work.XXXXXX")
container=""
cleanup() {
  if [[ -n "${container}" ]]; then
    "${ENGINE}" rm -f "${container}" >/dev/null || true
  fi
  rm -rf "${work}"
}
trap cleanup EXIT

echo "exporting ${IMAGE} with ${ENGINE}"
if [[ "${ENGINE}" == podman ]]; then
  podman save --format docker-archive --output "${work}/${NAME}.tar" "${IMAGE}"
else
  docker save --output "${work}/${NAME}.tar" "${IMAGE}"
fi

container=$("${ENGINE}" create "${IMAGE}")
"${ENGINE}" cp "${container}:/ws/protos/flowstate/${NAME}.manifest.textproto" "${work}/"
"${ENGINE}" cp "${container}:/ws/protos/flowstate/${NAME}_default_config.textproto" "${work}/"
"${ENGINE}" cp \
  "${container}:/opt/ros/overlay/share/flowstate_realsense/${NAME}_protos.desc" \
  "${work}/"

cd "${REPO}"
# Build into the temp dir, then move bundle and checksum into place, so a
# failed or interrupted build never leaves a bundle without its .sha256 (or a
# checksum of an older bundle). The temp dir is removed by the EXIT trap.
rm -f "${OUT}/${NAME}.bundle.tar" "${OUT}/${NAME}.bundle.tar.sha256"
"${BAZEL[@]}" run @intrinsic-core//intrinsic_sdk/intrinsic/tools/inbuild -- \
  service bundle \
  --manifest "${work}/${NAME}.manifest.textproto" \
  --default_config "${work}/${NAME}_default_config.textproto" \
  --file_descriptor_set "${work}/${NAME}_protos.desc" \
  --oci_image "${work}/${NAME}.tar" \
  --output "${work}/${NAME}.bundle.tar"
(cd "${work}" && sha256sum "${NAME}.bundle.tar" > "${NAME}.bundle.tar.sha256")
mv -f "${work}/${NAME}.bundle.tar" "${OUT}/${NAME}.bundle.tar"
mv -f "${work}/${NAME}.bundle.tar.sha256" "${OUT}/${NAME}.bundle.tar.sha256"
echo "wrote ${OUT}/${NAME}.bundle.tar"
echo "image ${IMAGE}: $("${ENGINE}" image inspect --format '{{.Id}}' "${IMAGE}")"
cat "${OUT}/${NAME}.bundle.tar.sha256"
