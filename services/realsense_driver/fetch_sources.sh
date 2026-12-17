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

# Run by the Dockerfile (not by hand): fetches the pinned sources, checks them,
# applies the patches, and leaves the colcon workspace in ${WS}/src, the two
# Intrinsic protos in ${WS}/protos and the sources' licences and provenance in
# ${DOC}. It fails closed: a commit, tag or file that is not the pinned one,
# or a hash that does not match, stops the build. README.md, "Pinned sources".
#
# The drivers repo's commit is the head of an open pull request, which can be
# force-pushed away. If the fetch fails, ${MIRROR}/drivers.bundle (a git
# bundle) or ${MIRROR}/drivers.tar.gz (the tree, without .git) is used, and
# either must match DRIVERS_TREE_SHA256 like the fetched tree does (the hash
# covers paths, contents, the executable bit and symlink targets).

set -o errexit -o nounset -o pipefail

: "${DRIVERS_REPO:?}" "${DRIVERS_COMMIT:?}" "${DRIVERS_TREE_SHA256:?}"
: "${SDK_ROS_COMMIT:?}" "${RMW_ZENOH_TAG:?}" "${RMW_ZENOH_COMMIT:?}"
: "${INTRINSIC_CORE_COMMIT:?}" "${RUNTIME_CONTEXT_PROTO_SHA256:?}"
: "${TRANSFER_PROTO_SHA256:?}" "${INTRINSIC_CORE_LICENSE_SHA256:?}"
WS="${WS:-/ws}"
MIRROR="${MIRROR:-/mirror}"
PATCHES="${PATCHES:-/ws/patches}"
DOC="${DOC:-/usr/share/doc/realsense_driver}"
FETCH="${WS}/fetch"

die() {
  echo "fetch_sources: $*" >&2
  exit 1
}

# sha256 over one line per file or symlink, sorted by path: the path, the
# executable bit and the content hash of a regular file, or the target of a
# symlink. Independent of the git and tar versions (and the umask) that made
# the tree: the same for a checkout, a git bundle's checkout and an extracted
# tarball. A .git below the top level, any other kind of entry (device, fifo)
# and, with "nogit", a top-level .git (a tarball is documented as without one)
# stop the build instead of being skipped or hashed.
tree_sha256() { # dir [nogit]
  local dir="$1" path
  if [[ "${2:-}" == nogit && -e "${dir}/.git" ]]; then
    die "${dir} contains a .git"
  fi
  [[ -z "$(find "${dir}" -mindepth 2 -name .git -print -quit)" ]] \
    || die "${dir} contains a nested .git"
  [[ -z "$(find "${dir}" -path "${dir}/.git" -prune -o \
    ! -type f ! -type l ! -type d -print -quit)" ]] \
    || die "${dir} contains an entry that is neither file, directory nor link"
  # One line per entry: a newline in a path or link target would make the
  # listing ambiguous.
  [[ -z "$(find "${dir}" -path "${dir}/.git" -prune -o -name $'*\n*' -print -quit)" ]] \
    || die "${dir} contains a path with a newline"
  [[ -z "$(find "${dir}" -path "${dir}/.git" -prune -o -type l -lname $'*\n*' -print -quit)" ]] \
    || die "${dir} contains a symlink target with a newline"
  (
    cd "${dir}"
    while IFS= read -r -d '' path; do
      if [[ -L "${path}" ]]; then
        printf -- 'L %s -> %s\n' "${path}" "$(readlink -- "${path}")"
      elif [[ -n "$(find "${path}" -maxdepth 0 -perm /111)" ]]; then
        printf -- 'x %s  %s\n' "$(sha256sum -- "${path}" | cut -d' ' -f1)" "${path}"
      else
        printf -- '- %s  %s\n' "$(sha256sum -- "${path}" | cut -d' ' -f1)" "${path}"
      fi
    done < <(find . -path ./.git -prune -o \( -type f -o -type l \) -print0 \
      | LC_ALL=C sort -z)
  ) | sha256sum | cut -d' ' -f1
}

# Returns non-zero on any failure (the && chain: errexit does not apply when
# the caller tests it).
fetch_commit() { # repo dir commit
  mkdir -p "$2" \
    && git -C "$2" init -q \
    && git -C "$2" fetch -q --depth 1 "$1" "$3" \
    && git -C "$2" checkout -q FETCH_HEAD \
    && [[ "$(git -C "$2" rev-parse HEAD)" == "$3" ]]
}

fetch_drivers() {
  local dir="${FETCH}/drivers" nogit=""
  if fetch_commit "${DRIVERS_REPO}" "${dir}" "${DRIVERS_COMMIT}"; then
    echo "drivers: fetched ${DRIVERS_COMMIT} from ${DRIVERS_REPO}"
  else
    echo "drivers: fetching ${DRIVERS_COMMIT} from ${DRIVERS_REPO} failed" >&2
    rm -rf "${dir}"
    mkdir -p "${dir}"
    if [[ -f "${MIRROR}/drivers.bundle" ]]; then
      echo "drivers: using ${MIRROR}/drivers.bundle" >&2
      git -C "${dir}" init -q
      git -C "${dir}" fetch -q "${MIRROR}/drivers.bundle" '+refs/*:refs/mirror/*'
      git -C "${dir}" checkout -q --detach "${DRIVERS_COMMIT}"
      [[ "$(git -C "${dir}" rev-parse HEAD)" == "${DRIVERS_COMMIT}" ]] \
        || die "the bundle's checkout is not ${DRIVERS_COMMIT}"
    elif [[ -f "${MIRROR}/drivers.tar.gz" ]]; then
      echo "drivers: using ${MIRROR}/drivers.tar.gz" >&2
      tar -xzf "${MIRROR}/drivers.tar.gz" -C "${dir}"
      nogit=nogit
    else
      die "no ${DRIVERS_COMMIT} and no mirror: see README.md, 'Pinned sources'"
    fi
  fi
  local actual
  actual="$(tree_sha256 "${dir}" ${nogit})"
  [[ "${actual}" == "${DRIVERS_TREE_SHA256}" ]] \
    || die "drivers tree sha256 ${actual}, pinned ${DRIVERS_TREE_SHA256}"
}

download() { # url sha256 destination
  mkdir -p "$(dirname "$3")"
  curl --fail --silent --show-error --location --retry 3 --output "$3" "$1"
  echo "$2  $3" | sha256sum --check --status \
    || die "$1: sha256 is $(sha256sum "$3" | cut -d' ' -f1), pinned $2"
}

# Copies the licence-like files of a source tree (and of the packages used from
# it) to ${DOC}/licenses/<name>.
copy_licenses() { # name srcdir [subdir...]
  local name="$1" src="$2" sub found=0 f
  shift 2
  for sub in "" "$@"; do
    mkdir -p "${DOC}/licenses/${name}/${sub}"
    while IFS= read -r -d '' f; do
      cp "${f}" "${DOC}/licenses/${name}/${sub}/"
      found=1
    done < <(find "${src}/${sub}" -maxdepth 1 -type f \
      \( -iname 'LICENSE*' -o -iname 'NOTICE*' -o -iname 'COPYING*' \
         -o -iname 'AUTHORS*' \) -print0)
  done
  [[ "${found}" == 1 ]] || die "no licence file in ${src}"
  [[ -f "${DOC}/licenses/${name}/LICENSE" ]] || die "no LICENSE in ${src}"
}

mkdir -p "${FETCH}" "${DOC}/patches" "${WS}/src"

fetch_drivers
git -C "${FETCH}/drivers" apply \
  "${PATCHES}/flowstate_realsense_lyrical.patch" \
  "${PATCHES}/flowstate_service_protobuf.patch" \
  "${PATCHES}/flowstate_realsense_asset_id.patch"
copy_licenses intrinsic-ros-camera-drivers "${FETCH}/drivers" \
  flowstate_common flowstate_realsense

fetch_commit https://github.com/intrinsic-ai/sdk-ros "${FETCH}/sdk-ros" \
  "${SDK_ROS_COMMIT}" || die "cannot fetch sdk-ros ${SDK_ROS_COMMIT}"
copy_licenses sdk-ros "${FETCH}/sdk-ros" snapshot_interfaces abseil_cpp_vendor

# The release is named by its tag, and pinned by the commit the tag must be.
mkdir -p "${FETCH}/rmw_zenoh"
git -C "${FETCH}/rmw_zenoh" init -q
git -C "${FETCH}/rmw_zenoh" fetch -q --depth 1 \
  https://github.com/ros2/rmw_zenoh "refs/tags/${RMW_ZENOH_TAG}"
git -C "${FETCH}/rmw_zenoh" checkout -q FETCH_HEAD
[[ "$(git -C "${FETCH}/rmw_zenoh" rev-parse 'HEAD^{commit}')" \
  == "${RMW_ZENOH_COMMIT}" ]] \
  || die "tag ${RMW_ZENOH_TAG} is not ${RMW_ZENOH_COMMIT}"
git -C "${FETCH}/rmw_zenoh" apply \
  "${PATCHES}/rmw_zenoh_old_attachment_format.patch"
copy_licenses rmw_zenoh "${FETCH}/rmw_zenoh" rmw_zenoh_cpp

mv "${FETCH}/drivers/flowstate_common" \
  "${FETCH}/drivers/flowstate_realsense" \
  "${FETCH}/sdk-ros/snapshot_interfaces" \
  "${FETCH}/sdk-ros/abseil_cpp_vendor" \
  "${FETCH}/rmw_zenoh/rmw_zenoh_cpp" \
  "${WS}/src/"
rm -rf "${FETCH}"

# From intrinsic-core: the two protos flowstate_service needs, and its licence.
raw="https://raw.githubusercontent.com/intrinsic-ai/intrinsic-core/${INTRINSIC_CORE_COMMIT}"
download "${raw}/intrinsic_apis/intrinsic/resources/proto/runtime_context.proto" \
  "${RUNTIME_CONTEXT_PROTO_SHA256}" \
  "${WS}/protos/intrinsic/resources/proto/runtime_context.proto"
download "${raw}/intrinsic_apis/intrinsic/kubernetes/workcell_spec/proto/transfer.proto" \
  "${TRANSFER_PROTO_SHA256}" \
  "${WS}/protos/intrinsic/kubernetes/workcell_spec/proto/transfer.proto"
download "${raw}/LICENSE" "${INTRINSIC_CORE_LICENSE_SHA256}" \
  "${DOC}/licenses/intrinsic-core/LICENSE"

find "${DOC}/licenses" -type d -empty -delete
cp "${PATCHES}"/*.patch "${DOC}/patches/"
cat > "${DOC}/SOURCES.txt" <<EOT
The sources this image was built from (see README.md of the repository this
image comes from, "Pinned sources" and "Licences"):

intrinsic-ros-camera-drivers ${DRIVERS_REPO}
  commit ${DRIVERS_COMMIT}, file-tree sha256 ${DRIVERS_TREE_SHA256}
sdk-ros https://github.com/intrinsic-ai/sdk-ros
  commit ${SDK_ROS_COMMIT}
rmw_zenoh https://github.com/ros2/rmw_zenoh
  tag ${RMW_ZENOH_TAG}, commit ${RMW_ZENOH_COMMIT}
intrinsic-core https://github.com/intrinsic-ai/intrinsic-core
  commit ${INTRINSIC_CORE_COMMIT}: runtime_context.proto, transfer.proto, LICENSE

The patches applied are in patches/, each with its provenance in its header.
Licence files of these sources are in licenses/. Ubuntu, ROS and the other
packages installed from apt carry their own in /usr/share/doc/<package>.
EOT
