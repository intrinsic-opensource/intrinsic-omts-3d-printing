# RealSense driver service (ROS 2 Lyrical)

The Intel RealSense driver that Intrinsic's `ros_camera_service` talks to,
built as an image for Ubuntu 26.04 and ROS 2 Lyrical. It is the
`flowstate_realsense` adapter from
[intrinsic-ros-camera-drivers PR #56](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56):
it serves the `describe`, `snapshot` and `discover` services for every
RealSense camera on the host (or the serials in its config) over
`rmw_zenoh_cpp`. Step 3d of `research/REALSENSE_PERCEPTION_PLAN.md`.

## Why not the PR's image

The PR's `Dockerfile.flowstate_service` builds on ROS 2 Jazzy and compiles
`intrinsic_sdk_ros`, with its vendored gRPC chain, from source: hours without a
cache. The cluster does not need Jazzy, only zenoh with the platform's old
attachment format and the `snapshot_interfaces` services. This image builds in
about 3 minutes from `ros:lyrical`, Lyrical's packages (librealsense2,
realsense2_camera) and pinned upstream commits, with three patches:

| Patch | On | What |
| :--- | :--- | :--- |
| `rmw_zenoh_old_attachment_format.patch` | ros2/rmw_zenoh 0.10.6 | Reads the old 77-byte attachment format the platform sends, as well as the new one (the change of `codebot/rmw_zenoh` 05cdda05, the fork the PR pins for Jazzy). Without it the driver aborts on the camera service's first query. |
| `flowstate_realsense_lyrical.patch` | PR #56 head | Builds on Lyrical (no `ament_target_dependencies`, `-fPIC` on the helpers library, installs `libflowstate_realsense.so`) and fixes a segfault on shutdown. |
| `flowstate_service_protobuf.patch` | PR #56 head | Builds the service entry point (`flowstate_service`) without `intrinsic_sdk_ros`, against plain protobuf, when `FLOWSTATE_SERVICE_PROTO_DIR` is set; it also installs the config's descriptor set, which the bundle needs. |

`runtime_context.proto` and its import come from intrinsic-core at the repo's
`INTRINSIC_CORE_COMMIT` (`MODULE.bazel`).

## Build

```bash
services/realsense_driver/build_image.sh     # -> localhost/realsense_driver:latest
```

## Bundle

```bash
services/realsense_driver/build_bundle.sh [output dir]
# -> ~/.cache/omts/realsense_driver/realsense_driver.bundle.tar by default
```

Asset `ai.intrinsic.realsense_driver`, packaged with `inbuild` from the repo's
intrinsic-core (`bazel run @intrinsic-core//intrinsic_sdk/intrinsic/tools/inbuild`),
so its version follows `INTRINSIC_CORE_COMMIT`. The manifest and default config
are the PR's (`flowstate_realsense/flowstate/`), and the descriptor set is the
one the image's build wrote; the script takes all three from the image. The
default config is empty, so the driver serves every RealSense camera on the
host. The bundle is about 3 GB (the image keeps its build tools).

## Run on the host (outside the cluster)

As the cluster would run it (host network, privileged, `/dev/bus/usb`, a
runtime config with the serials), with nothing else holding the camera:

```bash
SERIALS="002422064312" services/realsense_driver/run_on_host.sh
```

It reaches the cluster's zenoh router at `localhost:17447` (the image's
default, the `zenoh-router-host` service); `ZENOH_ENDPOINT` overrides it.
Then `bazel run //research/tools:capture_camera` (with the flags of the
deployed `perception_check_solution`) captures through the cluster.
