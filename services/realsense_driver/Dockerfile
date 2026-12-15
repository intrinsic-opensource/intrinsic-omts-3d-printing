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

# The RealSense driver service on ROS 2 Lyrical (Ubuntu 26.04): the
# flowstate_realsense adapter (intrinsic-ros-camera-drivers PR #56) that serves
# Intrinsic's ros_camera_service. Built from packages and pinned upstream
# commits plus the patches in patches/, instead of the PR's Jazzy image, which
# compiles intrinsic_sdk_ros from source (README.md). Architecture neutral:
# nothing here names x86-64 (README.md, "Architectures").
#
#   services/realsense_driver/build_image.sh

# The base image, by the digest of its multi-arch index (amd64 and arm64),
# resolved on 2026-12-15 from docker.io/library/ros:lyrical. To refresh it:
#   docker buildx imagetools inspect docker.io/library/ros:lyrical
# and take the top-level "Digest:", then rebuild and update the README.
ARG ROS_IMAGE=docker.io/library/ros:lyrical@sha256:2c189bf7c3778598c7e3146caaad8a5bef6c68a35994656ba1374248e8bab65f

# Empty unless build_image.sh is given DRIVERS_MIRROR (a directory with
# drivers.bundle or drivers.tar.gz): `--build-context drivers_mirror=<dir>`
# replaces it. See README.md, "Pinned sources".
FROM scratch AS drivers_mirror

FROM ${ROS_IMAGE}

# intrinsic-ros-camera-drivers PR #56 head: an open, unmerged pull request, so
# the commit can disappear; DRIVERS_TREE_SHA256 (fetch_sources.sh) identifies
# its files for a mirror. DRIVERS_REPO may name a fork.
ARG DRIVERS_REPO=https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers
ARG DRIVERS_COMMIT=979c28617d54e9ca1e6b9d357e1a8968a828fca3
ARG DRIVERS_TREE_SHA256=a5f874ace64b0efa0c2e4e25ae56336ce6f28be3427ec96043fcfe0d5fe955e1
# sdk-ros, for snapshot_interfaces and abseil_cpp_vendor.
ARG SDK_ROS_COMMIT=f55424c9f7ebff70ffe180e2a2e11a5dd0be63f5
# rmw_zenoh_cpp release 0.10.6, pinned by the commit its tag must resolve to,
# patched to read the platform's old attachment format. This is NOT the
# release Lyrical ships (apt has rmw_zenoh_cpp 0.10.8 and zenoh_cpp_vendor
# 0.10.8): the source is older than the zenoh vendor package it builds
# against; README.md, "Known differences".
ARG RMW_ZENOH_TAG=0.10.6
ARG RMW_ZENOH_COMMIT=4e17ccfb9e114c87ac87b802e705b60e283b4115
# For runtime_context.proto and transfer.proto: the repo's
# INTRINSIC_CORE_COMMIT (MODULE.bazel, passed in by build_image.sh), and the
# files' sha256 at that commit. When MODULE.bazel moves to another commit the
# build stops here: take the new hashes with
#   curl -sL <raw url of the file at the new commit> | sha256sum
ARG INTRINSIC_CORE_COMMIT
ARG RUNTIME_CONTEXT_PROTO_SHA256=774b9cae1dcbfd145cba0539c547ffa9a75344dc5cd18481bfe6b320a437446c
ARG TRANSFER_PROTO_SHA256=81433161247c13961aaa3e6a4ef96437a5a11ddffb0a492ff4fc8cde5787cd24
ARG INTRINSIC_CORE_LICENSE_SHA256=cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30

ENV ROS_HOME=/tmp
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Sources, patches and licences. The patches, the script and the mirror are
# bind mounts: none of them stays in a layer (the patches and the licences are
# in /usr/share/doc/realsense_driver).
RUN --mount=type=bind,source=patches,target=/ws/patches \
    --mount=type=bind,source=fetch_sources.sh,target=/ws/fetch_sources.sh \
    --mount=type=bind,from=drivers_mirror,target=/mirror \
    DRIVERS_REPO="${DRIVERS_REPO}" DRIVERS_COMMIT="${DRIVERS_COMMIT}" \
    DRIVERS_TREE_SHA256="${DRIVERS_TREE_SHA256}" \
    SDK_ROS_COMMIT="${SDK_ROS_COMMIT}" \
    RMW_ZENOH_TAG="${RMW_ZENOH_TAG}" RMW_ZENOH_COMMIT="${RMW_ZENOH_COMMIT}" \
    INTRINSIC_CORE_COMMIT="${INTRINSIC_CORE_COMMIT}" \
    RUNTIME_CONTEXT_PROTO_SHA256="${RUNTIME_CONTEXT_PROTO_SHA256}" \
    TRANSFER_PROTO_SHA256="${TRANSFER_PROTO_SHA256}" \
    INTRINSIC_CORE_LICENSE_SHA256="${INTRINSIC_CORE_LICENSE_SHA256}" \
    /ws/fetch_sources.sh

# libabsl-dev lets abseil_cpp_vendor use the system Abseil instead of building
# its own. intrinsic_sdk_ros is in flowstate_realsense's package.xml but only
# needed for the upstream (Jazzy) service build. The apt packages are not
# pinned: the versions this resolved are recorded in apt-packages.txt.
# hadolint ignore=DL3008
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      libabsl-dev libprotobuf-dev protobuf-compiler \
      ros-lyrical-ament-cmake-vendor-package \
    && rosdep update -q --rosdistro lyrical \
    && rosdep install -y -q --from-paths /ws/src --ignore-src \
      --rosdistro lyrical --skip-keys intrinsic_sdk_ros \
    && rm -rf /var/lib/apt/lists/* \
    && dpkg-query -W -f='${Package}=${Version} ${Architecture}\n' \
      | LC_ALL=C sort \
      > /usr/share/doc/realsense_driver/apt-packages.txt

# /ros_entrypoint.sh gets one more line, sourcing the overlay; the grep stops
# the build if the base image's script changed and the edit did nothing.
WORKDIR /ws
# rmw_zenoh_cpp is built first, on its own: RMW_IMPLEMENTATION=rmw_zenoh_cpp
# makes CMake's find_package(rclcpp) in the other packages look for it, but
# none of them depends on it, so one colcon run starts them before it is
# installed and they fail depending on timing.
# hadolint ignore=SC2016
RUN . /opt/ros/lyrical/setup.sh \
    && colcon build \
      --merge-install --install-base /opt/ros/overlay \
      --packages-select rmw_zenoh_cpp \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && . /opt/ros/overlay/setup.sh \
    && colcon build \
      --merge-install --install-base /opt/ros/overlay \
      --packages-up-to flowstate_realsense \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DFLOWSTATE_SERVICE_PROTO_DIR=/ws/protos \
    && mkdir -p /ws/protos/flowstate \
    && cp /ws/src/flowstate_realsense/flowstate/realsense_driver.manifest.textproto \
      /ws/src/flowstate_realsense/flowstate/realsense_driver_default_config.textproto \
      /ws/src/flowstate_realsense/flowstate/realsense_driver_config.proto \
      /ws/protos/flowstate/ \
    && rm -rf /ws/build /ws/log /ws/src \
    && sed --in-place \
      --expression '$isource "/opt/ros/overlay/setup.bash" --' \
      /ros_entrypoint.sh \
    && grep --quiet '^source "/opt/ros/overlay/setup.bash" --$' /ros_entrypoint.sh \
    && grep --quiet '^exec "\$@"$' /ros_entrypoint.sh

# /ws/protos stays: run_on_host.sh encodes a runtime config with it, and
# build_bundle.sh takes the manifest and default config from it.
ENV RUST_LOG=info
# As in the PR's image: the zenoh router a host-network pod reaches.
ENV ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:17447"]'

# At the end, so that a change here does not rebuild the layers above.
ARG ROS_IMAGE
LABEL org.opencontainers.image.title="RealSense driver service (ROS 2 Lyrical)" \
      org.opencontainers.image.source="https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing" \
      org.opencontainers.image.base.name="${ROS_IMAGE}" \
      org.opencontainers.image.licenses="Apache-2.0 (the sources built here; see /usr/share/doc/realsense_driver)" \
      omts.drivers.commit="${DRIVERS_COMMIT}" \
      omts.rmw_zenoh.commit="${RMW_ZENOH_COMMIT}"

# Runs as root: the cluster starts it privileged (README.md, "Privileges").
CMD ["/opt/ros/overlay/lib/flowstate_realsense/flowstate_service"]
