# Plan: RealSense D415 pose estimation on a known box (step 3)

Branch `feat/realsense-adapter`, started 2026-12-09. Status: **3a unblocked (2026-12-09); see the status section.**

## Goal

Run pose estimation on a real, simple box of known size (14 x 9 x 5 cm, at an
arbitrary angle on the table), using the Intel RealSense D415 through the
Intrinsic cluster. No arm is involved. The solution keeps working
with the Orbbec: a `//:camera` flag picks the camera, `orbbec` stays the default.

This is the "real-world perception" step that comes before mounting the camera on
the reBot's wrist (`research/HANDOFF.md`, section 5). Mount, `view` and
camera-to-robot calibration follow it and are not part of this plan.

## Starting point

* The camera adapter is
  [intrinsic-ros-camera-drivers PR #56](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56)
  (`flowstate_realsense`, open, unreviewed). It serves the `describe` and `snapshot`
  services Intrinsic's `ros_camera_service` expects. Its state, the four local fixes
  and the commands are in `~/ros_cameras_ws/src/intrinsic-ros-camera-drivers/HANDOFF.md`.
* On this D415 (serial `002422064312`, USB 3.2, 1280x720 at 30 fps), outside the
  cluster and on ROS Lyrical: `discover`, `describe` and `snapshot` work. Nothing has
  touched the cluster.
* Sensor ids from the adapter: 1 rgb (rgb8), 2 depth (32FC1 metres, aligned to
  color, so it shares the color intrinsics), 3 ir_left, 4 ir_right (mono8).
* The Orbbec layout differs: 1 rgb, 2 and 3 IR, **4 depth**. The app's `sensor_ids`
  is `[1, 4]` today and the estimator's `sensor_routing` names stereo sensors `2`
  and `3`. For the RealSense they become `[1, 2]` and `3`, `4`.
* The host: RTX 4090 (16 GB, enough for the pose estimator), ROS 2 Lyrical,
  podman (no docker), and a zenoh router reachable on port 7447.

## What the Orbbec pieces are, and their RealSense counterparts

| Orbbec today | RealSense |
| :--- | :--- |
| Hardware device `ai.intrinsic.orbbec_gemini_335le`: a scene object (SDF with Gazebo sensors), `ai.intrinsic.ros_camera_service` and a `CameraConfig` | A new hardware device built the same way (`basler.bzl` in Intrinsic Core is a template for it). Its SDF lists the sensors in the adapter's order, so sim and real use the same ids |
| `orbbec_gemini_driver`: a prebuilt bundle from this repo's GitHub Releases | The adapter as a service bundle, built from the PR's `flowstate/Dockerfile.flowstate_service` (step 3d). Its manifest asks for a privileged container with `/dev/bus/usb` |
| `configs/*/orbbec_gemini.updates.pbtxt`, `gemini_device_config.textproto` (`driver_type: "orbbec"`, serial) | A RealSense mount update and a config with `driver_type: "realsense"` and the serial |
| `vision.sensor_ids: [1, 4]`, `nvidia_pose_estimator_config.textproto` `sensor_routing` | `[1, 2]`, stereo `3` and `4` |
| Constants in `research/tools/cell.py` (camera box, FOV, `DEPTH_NEAR`) | Left alone until the camera goes on the arm |

## Steps, each ending in a demo

### 3a. Camera data reaches the cluster

Add the `//:camera` flag and a small perception-only solution (camera, nvidia pose
estimator, train service, the box's scene object). Run the PR's `spawner_node` on the
host with `rmw_zenoh_cpp` pointing at the cluster's router, deploy the solution in
real mode, and call `capture_images`.

* **Demo:** RGB and depth images saved from the cluster. Depth checked against a tape
  measure.
* Measure the D415's real minimum depth here and find the `rgb_camera.*` and depth
  module setting names with `ros2 param list`.

### 3b. The box as a scene object

Generate the 140 x 90 x 50 mm cuboid (mesh, SDF, manifest, as in
`models/test_cuboids`) and register it with `ai.omts.register_pose_estimator`
(SAM 3 prompt "object on a table"). The dimensions are the box's measured ones;
re-measure with calipers before generating, since the mesh size sets the pose.

* **Demo:** the estimator registered for the box.

### 3c. Pose estimation on the real box

A script (`research/tools/estimate_box.py`) captures once, runs
`estimate_pose_multi_view` and prints the pose. It uses the same skills as
`OrbbecVision`.

* **Demo:** the pose, and the estimator's visualization overlay on the image.
* **Checks** (box resting flat on its 14 x 9 cm face):
  * 10 repeats at one pose, for the spread.
  * Slide it a ruler-measured 10 cm and compare.
  * Several yaw angles (for example 0, 30, 60, 90 and 135 degrees, marked on the
    table with a protractor or a printed sheet) and compare the estimated yaw.
    A plain cuboid looks the same turned 180 degrees about its vertical axis, so
    compare yaw modulo 180 degrees; a flip of 180 degrees is not an error.
  * The box's up axis should match the table plane.
  * The box's offset from the camera, from the tape: agree to about 1 to 2 cm
    (the tape is the limit, not the estimator).
  * Proposed bar for the relative checks: about 5 mm and a few degrees (to be set).
  * Optional later: resting on its 14 x 5 cm or 9 x 5 cm face (three resting faces),
    which the pose estimator must also tell apart.

### 3d. The driver as a service bundle

Containerize the adapter with privileged USB access and install it, so nothing runs on
the host.

* **Demo:** 3c again with no host process.
* The PR's build script needs docker and an sdk-ros underlay; this host has podman.
  The Jetson target needs an arm64 build later.

#### Plan (2026-12-10): a Lyrical image, not the PR's Jazzy one

The PR's `Dockerfile.flowstate_service` builds on `ros:jazzy` and compiles
`intrinsic_sdk_ros` with its vendored gRPC chain from source: hours with no cache
(the base image its CI uses, `ghcr.io/intrinsic-dev/core-underlay`, is private).
Jazzy is upstream's choice, not a platform requirement: the cluster needs zenoh
with the old attachment format and the `snapshot_interfaces` services, which
Lyrical already serves (3a, 3c). The target is Ubuntu 26.04 and Lyrical, so build
that instead, from packages and the pieces already proven on the host:

| Piece | Source | Build cost |
| :--- | :--- | :--- |
| Base | `ros:lyrical` (Ubuntu 26.04, pulled) | none |
| librealsense, `realsense2_camera` | apt, `ros-lyrical-librealsense2` 2.58.4, `ros-lyrical-realsense2-camera` 4.58.4 | none |
| `rmw_zenoh_cpp` | ros2/rmw_zenoh tag 0.10.6 + the old-attachment-format patch (3a) | seconds |
| `snapshot_interfaces`, `flowstate_camera_common`, `flowstate_realsense` | PR #56 head `979c286` + the four local fixes (`lyrical-port.patch`) | minutes |
| `flowstate_service` (the entry point) | the PR's `flowstate_service.cc` (70 lines: reads `/etc/intrinsic/runtime_config.pb`, unpacks the serials, starts the spawner), built against Ubuntu's `libprotobuf` with `protoc` stubs for `runtime_context.proto` (and its imports, from `intrinsic_apis` at `INTRINSIC_CORE_COMMIT`) and `realsense_driver_config.proto`, instead of `intrinsic_sdk_ros` | seconds |
| Bundle | `inbuild service bundle` (sdk `v1.36.20260831`, as sdk-ros pins) with the PR's manifest (privileged, `/dev/bus/usb`, host network), the image from `podman save`, and a `protoc` descriptor set | seconds |

Everything lives in this repo under `services/realsense_driver/`: the Dockerfile,
the two patches, the small CMake for `flowstate_service`, and `build_bundle.sh`
(podman and inbuild). The Dockerfile fetches the pinned upstream commits and
applies the patches, so the image builds from this repo alone, not from the
uncommitted fixes in `~/ros_cameras_ws`.

Steps, each with a demo:

1. **The image runs on the host.** Build it with podman and run it with
   `--network host --privileged`, `/dev/bus/usb` mounted, a `runtime_config.pb`
   made with `protoc --encode` (the serial in the Any), and zenoh pointed at the
   cluster, in place of the host adapter. Demo: `capture_camera` gets all four
   images through the cluster, as in 3a. Checks the image, the new
   `flowstate_service` build and the zenoh endpoint before any Bazel or bundle work.
2. **The bundle.** `build_bundle.sh` writes `realsense_driver.bundle.tar`. Demo:
   `inbuild` accepts it and the embedded manifest decodes to the PR's settings.
3. **The bundle in the solution.** A repository rule reads the bundle's path from
   `--repo_env=REALSENSE_DRIVER_BUNDLE=<file>` (a placeholder when unset, so CI
   and default builds are unchanged), an opt-in flag adds the asset (with
   `configs/common/realsense_driver_manifest.textproto`, as for the Orbbec) and an
   instance `realsense_driver` to `perception_check_solution` under
   `--//:camera=realsense`. Stop the host adapter, deploy. Demo: 3c's estimate on
   the 40 mm cube with no host process.

Risks to check along the way:

* **The zenoh endpoint.** The PR's image connects to `tcp/localhost:17447`. This
  cluster exposes the router to host-network pods as `zenoh-router-host`, a k3s
  LoadBalancer on 10.99.0.1:17447. Whether `localhost:17447` reaches it from the
  host network is untested (step 1 shows it); if not, set the endpoint in the
  manifest's `env_vars`.
* **Privileged pods.** Not checked that the cluster admits a privileged pod with
  a host path. The Orbbec driver only asks for host network.
* **USB access from rootless podman** (step 1 only): `--privileged` in a rootless
  container may not see the camera's device nodes; `--group-add keep-groups` or
  running as root.
* **`inbuild` with a plain `protoc` descriptor set**: expected to work (it only
  needs the config proto's descriptors), not tried.
* **Drift from upstream.** The image no longer follows the PR's Dockerfile, so a
  change there must be ported by hand. Worth a note on the PR when it is commented.

**Step 1 done (2026-12-10).** `services/realsense_driver/build_image.sh` builds
the image in about 3 minutes (the five packages compile in 39 s); it is 2.97 GB,
single stage with the build tools, to slim later. `run_on_host.sh` runs it in
place of the host adapter: the service reads its runtime config, finds the D415
over `/dev/bus/usb`, and `capture_camera` gets all four images through the
cluster (depth median 0.580 m). Answers the zenoh risk: `localhost:17447`
reaches the cluster's router from the host network, so the manifest needs no
endpoint override. `flowstate_service` built against plain protobuf works, and
its descriptor set holds `realsense_driver.RealSenseDriverConfig`.

**Step 2 done (2026-12-10).** `services/realsense_driver/build_bundle.sh` writes
`~/.cache/omts/realsense_driver/realsense_driver.bundle.tar` (2.97 GB) in about
10 s. `inbuild` comes from the repo's intrinsic-core (a Bazel target, pinned by
`INTRINSIC_CORE_COMMIT`), not a download: the SDK release publishes no checksum
for it. The manifest, default config and descriptor set are taken from the
image. `inbuild` accepted the plain `protoc` descriptor set, and the embedded
manifest decodes to the PR's settings (privileged, `/dev/bus/usb`, host network
in real mode).

**Step 3 done, 3d done (2026-12-10).** `bazel/local_bundle.bzl` exposes the
bundle as `@realsense_driver_bundle//:realsense_driver.bundle.tar` from
`--repo_env=REALSENSE_DRIVER_BUNDLE=<file>`; unset, the label is a genrule that
fails with that hint, so `bazel build --nobuild //...` passes with and without
`--//:realsense_driver`. With `--//:camera=realsense --//:realsense_driver`,
`perception_check_solution` carries `ai.intrinsic.realsense_driver` (instance
`realsense_driver`). The deploy took about 90 s; the cluster admitted the
privileged pod with the `/dev/bus/usb` host path (`rs-realsense-driver-0`), which
found the D415 (USB 3.2). With no host process: the 40 mm cube estimate, three
runs, centre within 0.1 mm of each other and 19.3 mm above the table (20 mm
expected; the cube had been moved since the earlier runs).

Later, not in 3d: the arm64 image for the Jetson (the same Dockerfile, built on
the Jetson or with `--platform linux/arm64`), and publishing the bundle to GitHub
Releases (outward-facing, needs a go-ahead).

### 3e. The flag is complete

* **Demo:** `bazel build --nobuild //...` passes with `--//:camera=orbbec` and with
  `--//:camera=realsense`, and `bazel test //tests/...` passes. Orbbec cells are
  unchanged.

## Unknowns

1. **Zenoh compatibility.** Answered: Lyrical's `rmw_zenoh_cpp` works once patched to
   read the platform's old attachment format (status of 3a below).
2. **Real mode with no robot.** Answered: the camera-only solution deploys and serves
   images in real mode.
3. **Depth reaching the estimator.** Unchecked: how the cluster's camera importer maps
   the snapshot depth to the depth the estimator reads (`PIXEL_DEPTH`), and that
   `sensor_routing` with ids 3 and 4 behaves.
4. **D415 limits.** The handoff gives a minimum depth of about 0.45 m at 1280x720. I
   believe about 0.31 m at 848x480, not verified. Put the box 0.5 to 0.7 m away until
   measured.
5. **Detection and yaw on a plain box.** The 14 x 9 x 5 cm size is well inside the
   camera's view at 0.5 to 0.7 m (about 0.8 m wide at 0.6 m, from the D415's 69
   degree color FOV, which I have not checked on the device). The risk is the pose
   estimate's yaw on a textureless box, and the 180 degree symmetry above.
   **Detection on a plain box.** SAM 3 and FoundationPose should handle a matte box on
   a table; a glossy or textureless one with 11 to 30% missing depth could do badly.

## Decisions (2026-12-09)

* The box is matte with sharp corners. Colour: any matte colour that contrasts with
  the table; avoid black (weak depth from the stereo camera) and the table's own
  colour (SAM 3 must tell them apart).
* The camera is on a tripod looking at the table. No exact measurements: the ground
  truth is the box's offset from the camera, taken with a tape to about a centimetre
  (forward distance, sideways offset, height of the box's centre above the table).
  The estimated pose is compared with it in the camera's optical frame (x right,
  y down, z forward). The ruler-shift and yaw checks stay relative, which is more
  accurate than the tape.
* The adapter runs on the host first (3a); the bundle comes in 3d.

## Status of 3a (2026-12-09): unblocked, images reach the cluster

Deployed: `perception_check_solution` (real mode, RealSense instance
`perception_camera`, pod `rs-perception-camera-0` in `app-resources`). The host
adapter, on Lyrical with a patched `rmw_zenoh_cpp`, answers the cluster's camera
service, and `capture_camera` saves all four images.

What blocked it:

* `capture_camera.py` first failed with UNAVAILABLE: the camera utils dial the
  in-cluster gateway name (`istio-ingressgateway.app-ingress.svc.cluster.local`),
  which does not resolve on the host. Fixed by passing
  `channel=solution.grpc_channel` to `Camera.create_from_resource_handle`.
* Then the camera service timed out (`Timeout (10s) waiting for ROS service:
  0/realsense_002422064312/describe/**`) because the host adapter aborted on the
  query: `zenoh::ZException: Incorrect sequence size (Error code: -7)`.
  The platform sends the old rmw_zenoh attachment format (77 bytes, each field
  preceded by its name as a string: `sequence_number`, `source_timestamp`,
  `source_gid`). Lyrical's `rmw_zenoh_cpp` 0.10.6 only parses the new one
  (33 bytes, fields only), so it read the 15 of the string `"sequence_number"`
  as an array length and threw.

Fix, without Jazzy or a container: the pinned fork
(`codebot/rmw_zenoh` 05cdda05) changes one file,
`rmw_zenoh_cpp/src/detail/attachment_helpers.cpp`: on receive it accepts both
formats (picked by length, 77 or 33). It still sends the new format, which the
platform accepts. Lyrical's 0.10.6 has the same file, the same
`RMW_GID_STORAGE_SIZE` (16) and the same zenoh (1.8.0), so the patch applies
unchanged. Built as an overlay of `rmw_zenoh_cpp` alone (5 s, against the
installed `zenoh_cpp_vendor`):

```bash
mkdir -p ~/ros_zenoh_ws/src && cd ~/ros_zenoh_ws/src
git clone https://github.com/ros2/rmw_zenoh -b 0.10.6
# old_attachment_format.patch = git diff a16e02e..05cdda0 of the fork, that file only
cd rmw_zenoh && git apply ../old_attachment_format.patch && cd ../..
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --packages-select rmw_zenoh_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

Run the adapter with the overlay sourced between Lyrical and the camera workspace
(`~/ros_zenoh_ws/run_adapter.sh`): source `/opt/ros/lyrical/setup.bash`, then
`~/ros_zenoh_ws/install/local_setup.bash`, then
`~/ros_cameras_ws/install/local_setup.bash`; `RMW_IMPLEMENTATION=rmw_zenoh_cpp`,
`ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'`,
`ros2 run flowstate_realsense spawner_node`. Check that
`/proc/<pid>/maps` shows the overlay's `librmw_zenoh_cpp.so`.

Result: `capture_camera` gets sensors 1 rgb, 2 depth, 3 ir_left, 4 ir_right, all
1280x720; depth float32 in metres, 10% without a reading, 0.41 to 0.94 m. The
snapshot response format needed no change. The adapter exits cleanly on SIGINT.

So 3d is no longer needed for 3a and keeps its place.

Parameters (`ros2 param list /realsense/camera_002422064312`, adapter running on
the overlay): `rgb_camera.{enable_auto_exposure,exposure,gain,brightness,contrast,
gamma,saturation,sharpness,white_balance,enable_auto_white_balance,backlight_compensation,
power_line_frequency,color_profile,...}` and `depth_module.{enable_auto_exposure,
exposure,gain,laser_power,emitter_enabled,visual_preset,hdr_enabled,depth_profile,
infra_profile,...}`.

Capture of 2026-12-09 (upright white box at about 0.47 m, cardboard wall behind):
depth valid on 89.9% of pixels, minimum 0.414 m, 5th percentile 0.461 m, median
0.526 m, centre 100x100 median 0.474 m. So 0.41 m at 1280x720 works, a little under
the handoff's 0.45 m. The 848x480 minimum is still unmeasured.

Tape check (2026-12-09, a black retail box standing upright, tilted slightly
away): tape from the camera front to the box's front face 51 cm; depth 0.490 m on
the upper face and 0.510 m on the lower face (the face is tilted). Within 2 cm,
so depth is accurate at 0.5 m. Valid depth 90.2%, closest point 0.445 m.

Left for 3a: the 848x480 minimum depth. The test scenes had a white box on a white
table, which the decision above rules out for SAM 3.

## Status of 3b (2026-12-09): the estimator is registered

`perception_check_solution` now also carries the nvidia pose estimator (its own
config, `configs/perception_check/nvidia_pose_estimator_config.textproto`, with
`sensor_routing` detection `1`, stereo `3` and `4`), the train service, the
`estimate_pose_multi_view` and `register_pose_estimator` skills, and the box
(`models/perception_box/`, 140 x 90 x 50 mm, plain grey, `ai.omts.perception_box_140x90x50`,
instance `perception_box`). The models are opt in: deploy with
`--//:perception_models --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=...`.

`bazel run //research/tools:register_box` registered
`ai.omts.perception_box_estimator` (prompt "object on a table", confidence 0.25).
A deploy removes it, so run it again after each deploy. The dimensions are the
plan's nominal 140 x 90 x 50 mm; they were not caliper-measured, so re-measure the
real box before trusting pose offsets at the millimetre level (3c).

## Status of 3c (2026-12-09): the first estimates

`bazel run //research/tools:estimate_box -- --repeats N` captures (sensors 1 and
2), runs `estimate_pose_multi_view` with `update_object_pose` on `perception_box`
and prints the box's pose from the world: the camera sits at the world origin,
so this is the pose in the camera's optical frame. It works end to end with the
D415 through the cluster (the estimator's `PIXEL_DEPTH` input and sensor ids
need no change).

First scene: the retail box (the stand-in, nominal 140 x 90 x 50 mm) lying flat,
long axis across the view, about 0.47 m away. Ten repeats on a fixed scene: centre
x -0.012, y +0.140, z 0.473 to 0.474 m (about 1 mm apart), heading 108.4 to 109.0
degrees mod 180 (the long axis flips sign between runs: the 180 degree symmetry).
So the repeatability is far inside the 5 mm and few-degree bar. Not yet checked
against the tape or a protractor (accuracy), the table-plane tilt, or other yaws.
Before the scene was settled, three runs put the box at x -0.079 and its long
axis along the viewing direction, 27 degrees off the vertical: a wrong mode, on a
box that was then standing upright. Plan a check that stands the box on each face.

**3c closed (2026-12-10).** The estimates were checked by eye against the depth
point cloud in RViz (`~/omts-tools/cube_scene.py`, the camera placed from
`calibrate_scene`): the boxes sit on the cloud. One numeric check: the 40 mm
cube's centre came out 18.1 mm above the table (20 mm expected). The ruler,
protractor and tape checks were skipped (no ruler or protractor at hand), so the
yaw and position accuracy in millimetres and degrees is not measured; repeat
them if a later step needs those numbers (the grasp on the arm will show it).

## Camera pose from the depth image (2026-12-09)

`bazel run //research/tools:calibrate_scene -- --out calibration.json` fits a
plane to the table (the strip at the bottom of the image) and one to the wall
behind it (the top half) with RANSAC, so objects on the table drop out. It
reports the camera's height above the table, pitch below horizontal, roll, yaw to
the wall and the wall's distance, in a world with its origin on the table under
the camera, z up and x along the wall's horizontal normal. The angle between the
planes (90 degrees when the wall is square to the table) is the check on the fit.
On the tripod scene: 0.318 m high, 28 degrees below horizontal, roll about 1
degree, yaw about 3 to 4 degrees to the wall, wall 0.425 m ahead, planes 90.0
degrees apart. Two captures a little apart agree to about 0.3 degrees in pitch
and 1.5 degrees in yaw (the camera may have moved). Rerun it whenever the tripod
moves. `--depth_npy` fits a saved depth image.

## Small cubes: too close for the stereo depth, not too few pixels (2026-12-10)

The 25 and 40 mm cubes looked unreliable at 0.40 to 0.44 m. Pixels were not the
limit: at that range a pixel is about 0.45 mm and the cubes span 52 and 85 to 93
px per edge. Depth was. At 1280x720 the D415 measures nothing closer than
f x B / 126 px = 895.7 px x 55 mm / 126 = 0.391 m (every capture has its floor at
0.393 m), and coverage falls off well before that: on the table it is about 80% at
0.50 m, 60 to 65% at 0.40 to 0.44 m and 33% at 0.38 to 0.40 m (under 1 mm error
where present). On the cubes it was 3 to 30%, although the projector's dots are
clearly on their faces. With little depth the estimate drifted along the viewing
axis (17 and 54 mm ranges in two 40 mm series) and the 25 mm cube came out 4 to
10 degrees off vertical.

Camera moved back and levelled (cubes at about 0.58 m; `calibrate_scene`: 0.324 m
high, 29.6 degrees down, roll -1.3 degrees). Depth on the cubes: 97% (25 mm) and
100% (40 mm), with an edge blur of about 8 to 10 px (5 mm); the driver's depth
filters are all off. Each cube is still 40 and 64 px per edge. Repeated estimates
(rotation compared modulo the 24 symmetries of a cube):

| | 25 mm at 0.40 to 0.44 m | 25 mm at 0.58 m | 40 mm at 0.40 to 0.43 m | 40 mm at 0.58 m |
| :--- | :--- | :--- | :--- | :--- |
| runs | 2 x 6 | 7 | 2 x 6 | 6 |
| centre range along the view (z) | 2 to 4 mm | 1.4 mm | 17 and 54 mm | 0.3 mm |
| rotation, mean / max pair difference | 2.5 to 3.2 / 6 degrees | 2.0 / 3.9 degrees | 1.5 to 2.8 / 5.4 degrees | 0.5 / 0.7 degrees |
| tilt from the table normal | 4 to 10 degrees | 0.6 to 3.9 degrees | 1 to 4 degrees | 1.8 to 2.5 degrees |
| heading about the table normal (mod 90) | | 48.2 to 49.1 degrees | | 50.0 to 50.6 degrees |

So keep the parts at 0.5 m or more from the D415 at 1280x720. If a closer view is
needed (the wrist camera), the options are depth at 848x480 (limit about 0.26 m,
`depth_module.depth_profile` and `infra_profile` as camera settings), a disparity
shift (advanced mode, unchecked through the adapter), or a D405. Still open: the
yaw accuracy against a protractor (only repeatability is measured), on a part
without the cube's 90 degree symmetry; and whether the 40 mm cube's steady 2
degree tilt is the cube or the calibration (wall-table angle 88.9 degrees).

## Status of 3e (2026-12-10): done

`bazel build --nobuild //...` passes with `--//:camera=orbbec` and with
`--//:camera=realsense` (484 targets), and `bazel test //tests/...` passes (38
tests). `test_world_configs` had failed since `5529324`: its schema check did not
know `configs/perception_check/realsense_device_config.textproto`; it now parses
it as a `CameraConfig` with `driver_type: "realsense"` and a device id. Since
`6cb5c09` the RealSense work changes nothing under `configs/omts`, `configs/rebot`,
`configs/lab_bb_01`, `configs/common`, `src` or `skills`, and in the root `BUILD`
only adds the flag's `config_setting`s and the perception-check targets.

Left: 3d (the driver as a service bundle). A podman build of
`Dockerfile.flowstate_service` was started on 2026-12-09 and stopped in the
underlay stage; nothing was installed on the cluster.

## The measured cube in the simulated reBot cell (2026-12-10)

Goal: get a real estimate into the simulation as cheaply as possible and have
the arm pick the cube there, with the simulated wrist camera as for the printed
part. The RealSense estimate only sets where the cube is; there is no RealSense
in the simulated solution.

1. The estimate comes from the real-mode `perception_check_solution`
   (`estimate_box --json`), here the 40 mm cube of 11:44 (3 estimates, spread
   0.2 mm), moved into calibrate_scene's table frame: the cube is at
   (0.4740, -0.1336) from the point under the camera, yaw 47.6 deg (mod 90).
2. `view` puts the simulated wrist camera where the real one was relative to
   the table: the same height (0.324 m), pitch (29.6 deg down), roll
   (-1.3 deg) and heading, with the table frame's axes as root's. `view` (the
   tool pose) is in line with the reBot's base, y = 0, and not at the origin,
   where the arm would fold over its base. Along that line, `research/tools/
   cell.py`'s IK trades `view`'s joint margin against the grasp's: further out
   `view` gains margin and the cube, 0.49 m in front of the camera, moves out
   of reach. At x = 0.2375 the margins are 0.32 (`view`), 0.36 (grasp) and
   0.56 rad (pre-grasp); the arm and gripper stay at least 10 cm above the
   ground and the gripper does not block the camera's line of sight. The
   camera is then at root (0.1953, 0.0288, 0.3235) and the cube, the real
   offset from it, at root (0.6693, -0.1048), 0.677 m from the base (the 75 deg
   grasp leans outward); z is the model's half height, 0.020 (the estimate
   read 19.3 mm). Off the line, at root (0.150, -0.125) for the camera, the
   margins reach 0.47 rad.
3. Those numbers are in `configs/rebot/cube40.updates.pbtxt`, which
   `//:rebot_solution --//:cube40` loads. It also moves the printer (and the
   printed part on its bed) behind the robot, out of reach, and raises outfeed
   spot 0 by 5 mm for the cube's height.
4. `omts_app --config=configs/rebot/app_config_cube40.yaml` runs the reBot
   cycle unchanged on the cube: it registers an estimator for
   `ai.omts.perception_box_40x40x40`, finds the cube from `view` with the
   Orbbec in Gazebo, picks it from the ground and releases it at outfeed
   spot 0.

Demo: one cycle, `Execution successful`. The simulated estimate put the grasp
frame at (0.6694, -0.1047, 0.0199), 0.1 mm from the placed pose. The cube
ended at outfeed spot 0. Earlier versions also succeeded, 0.2 mm off: the
committed `view` with the table frame at the base, and the camera off the
line at (0.150, -0.125).

Each new measurement costs a real-mode deploy, the estimate, an edit of the
pbtxt and a sim deploy (or `apply_scene_updates --reset_sim`). Next, if the
hand edit gets in the way: a dev tool that writes the pbtxt from the estimate
and the calibration. Considered and dropped as too much for this demo: the
real camera inside the simulated solution. Intrinsic's `ros_camera_service`
proxies to Gazebo in simulation, and `capture_images` needs the camera as a
world object.

## The Benchy (2026-12-10)

A harder shape than the boxes: a real 3DBenchy in front of the RealSense,
estimated against `models/test_benchy` (the low-poly mesh, 59.5 x 31.0 x
48.0 mm, origin at its bounding box's centre, x along the hull, z up).
`perception_check_solution` now carries `ai.intrinsic.test_benchy` as the
instance `test_benchy`.

Recalibrated first: `calibrate_scene` gave 0.319 m above the table, 30.4 deg
down, roll -0.2 deg, yaw to the wall -2.2 deg, wall 0.585 m ahead; wall-table
angle 89.9 deg. Registered with
`register_box -- --scene_object ai.intrinsic.test_benchy --pose_estimator
ai.omts.test_benchy_estimator` (prompt "object on a table", confidence 0.25),
estimated with `estimate_box -- --object test_benchy --estimator
test_benchy_estimator --size 0.0595,0.031,0.048`, and moved into the table
frame (origin on the table under the camera, z up, x towards the wall):

| Placement | Estimates | Centre (mm) | Centre height (mm) | Hull heading (deg) | Mesh z from vertical |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | 5 | x 429.2 to 430.3, y -1.0 to -1.1 | 23.5 to 24.3 | 33.3 to 34.9 | 2 deg or less |
| 2 (the Benchy moved) | 1 | x 445.4, y -51.3 | 24.4 | 132.4 | 2 deg or less |

The pose is upright: the centre is 24 mm up, half the Benchy's height (lying
on its side it would be about 15.5 mm), and the mesh's z is vertical. The
five estimates of placement 1 agree to about 1 mm and 1.6 deg, and the
heading does not flip between them. That does not rule out a pose turned
180 deg about the vertical every time; the check is RViz, with the
estimate's bounding box over the depth cloud
(`~/omts-tools/cube_scene.py`, outside the repo). `estimate_box`'s
"short axis" is the mesh's z, which is the short side only for the
140 x 90 x 50 box; for the Benchy it is the 48 mm height.

## Open questions

* The patched overlay is a local build. For the Jetson and the bundle (3d), the
  fork or this patch has to be in the image; the PR's Dockerfile already pins the
  fork for Jazzy.

## Not in this plan

Camera mount on the arm, `view` and the offline checks for the D415's FOV and
minimum depth (`cell.py`, `cell_checks.py`), camera-to-robot calibration, the Jetson
arm64 build, publishing the driver bundle to GitHub Releases (outward-facing, needs
an explicit go-ahead), and the PR comment on intrinsic-ros-camera-drivers.
