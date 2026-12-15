# RealSense driver service (ROS 2 Lyrical)

The Intel RealSense driver that Intrinsic's `ros_camera_service` talks to,
built as an image for Ubuntu 26.04 and ROS 2 Lyrical. It is the
`flowstate_realsense` adapter from
[intrinsic-ros-camera-drivers PR #56](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56):
it serves the `describe`, `snapshot` and `discover` services for every
RealSense camera on the host (or the serials in its config) over
`rmw_zenoh_cpp`. Step 3d of `research/REALSENSE_PERCEPTION_PLAN.md`.

`perception_check_solution` installs it with `--//:camera=realsense
--//:realsense_driver --repo_env=REALSENSE_DRIVER_BUNDLE=<bundle>` (root
`BUILD`). Verified on 2026-12-10 against this repo's local cluster: the pod
found the D415 and the pose estimator ran on its images.

## What is in the bundle

`realsense_driver.bundle.tar` (about 3 GB), asset
`ai.intrinsic.realsense_driver`:

| File | What |
| :--- | :--- |
| `realsense_driver.tar` | The image, from `podman save --format docker-archive`. |
| `service_manifest.binarypb` | The PR's manifest (`flowstate_realsense/flowstate/realsense_driver.manifest.textproto`). Real mode: privileged, `/dev/bus/usb` mounted from the host, host network. Simulation: the same image, no settings. |
| `default_config.binarypb` | The PR's default `RealSenseDriverConfig`: no serials, so it serves every RealSense camera on the node. |
| `descriptors-transitive-descriptor-set.proto.bin` | The config proto's descriptors, written by `protoc` during the image build. |

### The image

Single stage on `ros:lyrical` (Ubuntu 26.04.1, ros-base), 2.97 GB.

Built from source, into `/opt/ros/overlay` (37 MB), at pinned commits:

| Package | Source | Patch |
| :--- | :--- | :--- |
| `flowstate_realsense`, `flowstate_camera_common` | intrinsic-ros-camera-drivers PR #56 head, `979c286` | `flowstate_realsense_lyrical.patch`, `flowstate_service_protobuf.patch` |
| `rmw_zenoh_cpp` | ros2/rmw_zenoh tag `0.10.6` | `rmw_zenoh_old_attachment_format.patch` |
| `snapshot_interfaces`, `abseil_cpp_vendor` | intrinsic-ai/sdk-ros `f55424c` | none |

`abseil_cpp_vendor` finds Ubuntu's Abseil and builds nothing.
`flowstate_service` also needs `runtime_context.proto` and its one import,
`transfer.proto`, which come from intrinsic-core at the repo's
`INTRINSIC_CORE_COMMIT` (`MODULE.bazel`).

From apt, not pinned (`rosdep` resolves the packages' dependencies). As
built on 2026-12-10: `ros-lyrical-librealsense2` 2.59.2,
`ros-lyrical-realsense2-camera` 4.59.2, `ros-lyrical-zenoh-cpp-vendor` 0.10.8
(zenoh-c 1.10.1), `ros-lyrical-rclcpp` 32.0.3, `libprotobuf-dev` 3.21.12,
`libabsl-dev` 20260107.

It starts like the PR's image: `/ros_entrypoint.sh` sources Lyrical and the
overlay, then runs `flowstate_service`. That reads
`/etc/intrinsic/runtime_config.pb`, which the cluster writes, unpacks the
serials and starts the spawner, which loads `realsense2_camera` in process.
The environment is also the PR's: `RMW_IMPLEMENTATION=rmw_zenoh_cpp`,
`ROS_HOME=/tmp`, `RUST_LOG=info`, and
`ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:17447"]'`, the
cluster's zenoh router as a host-network pod sees it.

`/ws/protos` stays in the image. It holds the two Intrinsic protos and a copy
of the PR's `flowstate_realsense/flowstate/` directory, from which
`build_bundle.sh` takes the manifest, default config and config proto, and
`run_on_host.sh` encodes a runtime config.

## How it differs from the PR's image

The PR's `flowstate_realsense/flowstate/Dockerfile.flowstate_service`, built
with its `build_service_bundle.sh`:

| | PR #56 | This image |
| :--- | :--- | :--- |
| Base | `ros:jazzy-ros-core` (Ubuntu 24.04), five stages; the result stage keeps only runtime packages | `ros:lyrical` (Ubuntu 26.04), one stage with the build tools |
| Sources | Copied from a local colcon workspace (`ADD src/...`), at whatever is checked out | Fetched from GitHub at pinned commits; the patches live in this repo |
| `rmw_zenoh_cpp` | The fork `codebot/rmw_zenoh` `05cdda05` (Jazzy line, zenoh-c 1.8.0), which reads the old attachment format | Lyrical's 0.10.6 with that same change as a patch, built against Lyrical's zenoh-c 1.10.1 |
| `flowstate_service` | Linked against `intrinsic_sdk_ros`, compiled from source with its vendored gRPC chain; hours without the private `core-underlay` image | The same source linked against plain protobuf (`flowstate_service_protobuf.patch`); seconds |
| librealsense, `realsense2_camera` | Jazzy's apt packages | Lyrical's apt packages (2.59.2 / 4.59.2 when built) |
| Driver code | PR head | PR head plus the Lyrical build fixes and a shutdown segfault fix (`flowstate_realsense_lyrical.patch`) |
| Image root | Also holds `service_manifest.binarypb`, `default_config.binarypb` and `parameter-descriptor-set.proto.bin` | Not copied; `inbuild` takes them as arguments |
| Bundle tool | `docker buildx`, then an `inbuild` binary downloaded from the SDK release that sdk-ros names | `podman`, then `inbuild` built from the repo's intrinsic-core (`@intrinsic-core//intrinsic_sdk/intrinsic/tools/inbuild`) |
| Build time | Hours (the `core_underlay` stage) | About 3 minutes; the five packages compile in 39 s |
| Manifest, default config, asset id, entry point, environment | | The same |

Unchanged in behaviour: the services it serves, the sensor ids (1 rgb,
2 depth aligned to colour in metres, 3 and 4 infrared), and the config. The one
behaviour change in the driver code is the shutdown fix. `StopDriver()` now
drops the cached images before it unloads `realsense2_camera`, whose library
owns the images' buffers. Without it the PR's adapter segfaulted on exit here,
on Lyrical; whether it does on Jazzy was not tried.

### The patches

| Patch | On | What |
| :--- | :--- | :--- |
| `rmw_zenoh_old_attachment_format.patch` | ros2/rmw_zenoh 0.10.6 | Reads the old 77-byte attachment format the platform sends (each field preceded by its name) as well as the new 33-byte one; it still sends the new one. The change is `codebot/rmw_zenoh` `05cdda05`'s, which applies unchanged. Without it the driver aborts on the camera service's first query (`Incorrect sequence size`). |
| `flowstate_realsense_lyrical.patch` | PR #56 head | Lyrical removed `ament_target_dependencies`; `-fPIC` on the static helpers library, which is linked into a shared one; installs `libflowstate_realsense.so`, which `spawner_node` needs; and the shutdown segfault fix above. |
| `flowstate_service_protobuf.patch` | PR #56 head | When `intrinsic_sdk_ros` is missing and `FLOWSTATE_SERVICE_PROTO_DIR` is set, builds `flowstate_service` against plain protobuf and installs `realsense_driver_protos.desc`. The upstream path is unchanged. |

### Known differences to watch

* **apt versions are not pinned.** A rebuild picks up whatever Lyrical ships
  that day, so the image can change without a change in this repo. It already
  differs from the host workspace, which has librealsense 2.58.4 and zenoh-c
  1.8.0.
* **`rmw_zenoh_cpp` source and zenoh vendor differ in version.** The patched
  source is 0.10.6, built against `zenoh-cpp-vendor` 0.10.8 (zenoh-c 1.10.1).
  It works with this cluster, but matching them (the 0.10.8 tag, if the patch
  applies, or pinning the vendor) would be safer.
* **Size.** One stage with `-dev` packages and compilers. Most of the size is
  OpenCV's development packages and what they pull in (VTK, LLVM, Mesa), which
  `realsense2_camera` brings in through `cv_bridge`; at run time it needs only
  the libraries. A runtime stage would bring it near the Orbbec driver's 695 MB.
* **Leftovers in `/ws/protos/flowstate/`.** The PR's Dockerfile and build
  script are copied along with the files that are used. They are harmless.
* **Asset id.** `ai.intrinsic.realsense_driver` is the PR's. If Intrinsic
  publishes an official bundle under the same id, the two would collide.
* **x86-64 only.** The Jetson needs an arm64 build.

## Build

```bash
services/realsense_driver/build_image.sh     # -> localhost/realsense_driver:latest
services/realsense_driver/build_bundle.sh [output dir]
# -> ~/.cache/omts/realsense_driver/realsense_driver.bundle.tar by default
```

## Your camera's serial

`configs/perception_check/realsense_device_config.textproto` carries the
serial of the D415 this was developed with. Replace `device_id` with yours
(`rs-enumerate-devices -s`, or the camera's label) before deploying
`perception_check_solution`; with another serial the camera is never found.

## Run on the host (outside the cluster)

As the cluster would run it (host network, privileged, `/dev/bus/usb`, a
runtime config with the serials), with nothing else holding the camera:

```bash
SERIALS="<your D415 serial>" services/realsense_driver/run_on_host.sh
```

It reaches the cluster's zenoh router at `localhost:17447` (the image's
default, the `zenoh-router-host` service); `ZENOH_ENDPOINT` overrides it.
Then `bazel run //research/tools:capture_camera` (with the flags of the
deployed `perception_check_solution`) captures through the cluster.
