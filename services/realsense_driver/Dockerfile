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
# compiles intrinsic_sdk_ros from source (README.md).
#
#   services/realsense_driver/build_image.sh

FROM docker.io/library/ros:lyrical

# intrinsic-ros-camera-drivers PR #56 head.
ARG DRIVERS_COMMIT=979c28617d54e9ca1e6b9d357e1a8968a828fca3
# sdk-ros, for snapshot_interfaces and abseil_cpp_vendor.
ARG SDK_ROS_COMMIT=f55424c9f7ebff70ffe180e2a2e11a5dd0be63f5
# The rmw_zenoh_cpp release Lyrical ships, patched to read the platform's old
# attachment format.
ARG RMW_ZENOH_TAG=0.10.6
# For runtime_context.proto: the repo's INTRINSIC_CORE_COMMIT (MODULE.bazel).
ARG INTRINSIC_CORE_COMMIT

ENV ROS_HOME=/tmp
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

COPY patches /ws/patches

RUN fetch() { \
      mkdir -p "$2" && git -C "$2" init -q \
      && git -C "$2" fetch -q --depth 1 "$1" "$3" \
      && git -C "$2" checkout -q FETCH_HEAD; \
    } \
    && fetch https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers \
      /ws/fetch/drivers "${DRIVERS_COMMIT}" \
    && git -C /ws/fetch/drivers apply \
      /ws/patches/flowstate_realsense_lyrical.patch \
      /ws/patches/flowstate_service_protobuf.patch \
    && fetch https://github.com/intrinsic-ai/sdk-ros \
      /ws/fetch/sdk-ros "${SDK_ROS_COMMIT}" \
    && git clone -q --depth 1 -b "${RMW_ZENOH_TAG}" \
      https://github.com/ros2/rmw_zenoh /ws/fetch/rmw_zenoh \
    && git -C /ws/fetch/rmw_zenoh apply \
      /ws/patches/rmw_zenoh_old_attachment_format.patch \
    && mkdir -p /ws/src \
    && mv /ws/fetch/drivers/flowstate_common \
      /ws/fetch/drivers/flowstate_realsense \
      /ws/fetch/sdk-ros/snapshot_interfaces \
      /ws/fetch/sdk-ros/abseil_cpp_vendor \
      /ws/fetch/rmw_zenoh/rmw_zenoh_cpp \
      /ws/src/ \
    && rm -rf /ws/fetch

ADD https://raw.githubusercontent.com/intrinsic-ai/intrinsic-core/${INTRINSIC_CORE_COMMIT}/intrinsic_apis/intrinsic/resources/proto/runtime_context.proto \
    /ws/protos/intrinsic/resources/proto/
ADD https://raw.githubusercontent.com/intrinsic-ai/intrinsic-core/${INTRINSIC_CORE_COMMIT}/intrinsic_apis/intrinsic/kubernetes/workcell_spec/proto/transfer.proto \
    /ws/protos/intrinsic/kubernetes/workcell_spec/proto/

# libabsl-dev lets abseil_cpp_vendor use the system Abseil instead of building
# its own. intrinsic_sdk_ros is in flowstate_realsense's package.xml but only
# needed for the upstream (Jazzy) service build.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      libabsl-dev libprotobuf-dev protobuf-compiler \
      ros-lyrical-ament-cmake-vendor-package \
    && rosdep update -q --rosdistro lyrical \
    && rosdep install -y -q --from-paths /ws/src --ignore-src \
      --rosdistro lyrical --skip-keys intrinsic_sdk_ros \
    && rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/lyrical/setup.sh \
    && cd /ws \
    && colcon build \
      --merge-install --install-base /opt/ros/overlay \
      --packages-up-to flowstate_realsense rmw_zenoh_cpp \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DFLOWSTATE_SERVICE_PROTO_DIR=/ws/protos \
    && cp -r /ws/src/flowstate_realsense/flowstate /ws/protos/flowstate \
    && rm -rf /ws/build /ws/log /ws/src \
    && sed --in-place \
      --expression '$isource "/opt/ros/overlay/setup.bash" --' \
      /ros_entrypoint.sh

# /ws/protos stays: run_on_host.sh encodes a runtime config with it.
ENV RUST_LOG=info
# As in the PR's image: the zenoh router a host-network pod reaches.
ENV ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:17447"]'

CMD ["/opt/ros/overlay/lib/flowstate_realsense/flowstate_service"]
