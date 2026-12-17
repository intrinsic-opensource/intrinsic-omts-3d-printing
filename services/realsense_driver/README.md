# RealSense driver service (ROS 2 Lyrical)

The Intel RealSense driver that Intrinsic's `ros_camera_service` talks to,
built as an image for Ubuntu 26.04 and ROS 2 Lyrical. It is the
`flowstate_realsense` adapter from
[intrinsic-ros-camera-drivers PR #56](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56):
it serves the `describe`, `snapshot` and `discover` services for every
RealSense camera on the host (or the serials in its config) over
`rmw_zenoh_cpp`.

`perception_check_solution` installs it with `--//:camera=realsense
--//:realsense_driver --repo_env=REALSENSE_DRIVER_BUNDLE=<bundle>` (root
`BUILD`). Verified on 2026-12-10 against this repo's local cluster, with the
image as it was then (before the changes of the review of PR #16, which were
tested only without a camera): the pod found the D415 and the pose estimator
ran on its images.

## What is in the bundle

`realsense_driver.bundle.tar` (about 930 MB as written by `docker save` (compressed layers; the 2026-12-10 bundle, saved with `podman save --format docker-archive`, which does not compress them, was about 3 GB)), asset
`ai.omts.realsense_driver`, vendor "OMTS (intrinsic-omts-3d-printing)". The id
is this project's, not `ai.intrinsic.realsense_driver`, because this is a
locally patched, unofficial build: it must not shadow an official asset or
claim Intrinsic as its vendor (`flowstate_realsense_asset_id.patch`).

| File | What |
| :--- | :--- |
| `realsense_driver.tar` | The image, from `podman save --format docker-archive` or `docker save`. |
| `service_manifest.binarypb` | The PR's manifest (`flowstate_realsense/flowstate/realsense_driver.manifest.textproto`) with the id changed. Real mode: privileged, `/dev/bus/usb` mounted from the host, host network. Simulation: the same image, no settings. |
| `default_config.binarypb` | The PR's default `RealSenseDriverConfig`: no serials, so it serves every RealSense camera on the node. |
| `descriptors-transitive-descriptor-set.proto.bin` | The config proto's descriptors, written by `protoc` during the image build. |

`configs/common/realsense_driver_manifest.textproto` is only what the root
`BUILD`'s `imported_asset_bundle` reads (the id and names); it must carry the
same id as the bundle's manifest, which is the one in the image and is what the
cluster installs.

### Privileges

The bundle's manifest asks the cluster for much more than the in-repo manifest
shows. The service runs as a pod with:

* `privileged: true`. The apt `librealsense` uses the V4L2 backend, which opens
  the camera through the host's `/dev/video*` and `/dev/media*` nodes, numbered
  as they enumerate; only a privileged container sees them.
* a `hostPath` volume of `/dev/bus/usb`, mounted at the same path (the manifest
  names the bus the video nodes hang on);
* `host_network: true`, so that it reaches the cluster's zenoh router at
  `localhost:17447` (and the ROS graph is the node's);
* root: the Dockerfile has no `USER`; device access in a privileged container
  needs it.

A privileged root container with host network is, in effect, root on that
node. Run this only on a cluster and node you trust, with a camera you mean
to use. `run_on_host.sh` runs it the same way (host network, `--privileged`);
it does not also mount `/dev/bus/usb`, because `--privileged` already shows
the host's whole `/dev`, which was checked with docker (`ls /dev/bus/usb` in a
`--privileged` container lists the host's buses); not checked with podman.

### The image

Single stage on `ros:lyrical` (Ubuntu 26.04.1, ros-base), about 2.9 GB on disk (`du` of the container filesystem; 934 MB as `docker save` exports it, compressed) as
built on 2026-12-15 (amd64).

Built from source, into `/opt/ros/overlay` (37 MB), at pinned commits:

| Package | Source | Patch |
| :--- | :--- | :--- |
| `flowstate_realsense`, `flowstate_camera_common` | intrinsic-ros-camera-drivers PR #56 head, `979c286` | `flowstate_realsense_lyrical.patch`, `flowstate_service_protobuf.patch`, `flowstate_realsense_asset_id.patch` |
| `rmw_zenoh_cpp` | ros2/rmw_zenoh tag `0.10.6` = commit `4e17ccf` | `rmw_zenoh_old_attachment_format.patch` |
| `snapshot_interfaces`, `abseil_cpp_vendor` | intrinsic-ai/sdk-ros `f55424c` | none |

`abseil_cpp_vendor` finds Ubuntu's Abseil and builds nothing.
`flowstate_service` also needs `runtime_context.proto` and its one import,
`transfer.proto`, which come from intrinsic-core at the repo's
`INTRINSIC_CORE_COMMIT` (`MODULE.bazel`), with their sha256 pinned in the
Dockerfile (a bump of `INTRINSIC_CORE_COMMIT` stops the build until the hashes
are updated; the Dockerfile says how).

From apt, not pinned (`rosdep` resolves the packages' dependencies). As built
on 2026-12-15: `ros-lyrical-librealsense2` 2.59.2, `ros-lyrical-realsense2-camera` 4.59.2, `ros-lyrical-zenoh-cpp-vendor` 0.10.8, `ros-lyrical-rclcpp` 32.0.3 (from the base image), `libprotobuf-dev` 3.21.12, `libabsl-dev` 20260107, 437 packages added to the 607 of the base image. The full list of installed packages
and versions is in the image: `/usr/share/doc/realsense_driver/apt-packages.txt`.
`rosdep update` also fetches the current rosdistro index, which is not pinned
either.

It starts like the PR's image: `/ros_entrypoint.sh` sources Lyrical and the
overlay, then runs `flowstate_service`. That reads
`/etc/intrinsic/runtime_config.pb`, which the cluster writes, unpacks the
serials and starts the spawner, which loads `realsense2_camera` in process.
The environment is also the PR's: `RMW_IMPLEMENTATION=rmw_zenoh_cpp`,
`ROS_HOME=/tmp`, `RUST_LOG=info`, and
`ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/localhost:17447"]'`, the
cluster's zenoh router as a host-network pod sees it.

`/ws/protos` stays in the image: the manifest, default config and config proto
of the PR's `flowstate_realsense/flowstate/` directory and the two Intrinsic
protos. `build_bundle.sh` takes the manifest and default config from it, and
`run_on_host.sh` encodes a runtime config with it.

## Pinned sources

The base image is pinned by the digest of its multi-arch index (amd64 and
arm64), resolved on 2026-12-15; the Dockerfile says how to refresh it. The
sources are pinned by commit, the `rmw_zenoh` release by its tag and the commit
the tag must be, and the protos by sha256. The build fails closed on any
mismatch. Each image also carries `/usr/share/doc/realsense_driver/SOURCES.txt`.
Built images are tagged `:latest` and `:<drivers commit>-<hash of the Dockerfile,
`fetch_sources.sh` and patches>` (`build_image.sh` prints it). The bundle's
`<bundle>.sha256` is written next to it by `build_bundle.sh`.

The drivers commit is the head of an **open, unmerged pull request**. If its
author force-pushes or GitHub drops the commit, the fetch fails. Mitigation:
the fetch also accepts a mirror, and the checkout, whichever way it was got,
must match `DRIVERS_TREE_SHA256` (a sha256 over one line per file or symlink: its path,
executable bit and content hash, or link target; independent of git and tar
versions and the umask. A nested `.git`, or a `.git` in a tarball, fails the build). Keep a mirror of the commit as
one of:

```bash
# A git bundle, from a full clone that still has the commit:
git clone https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers drivers
git -C drivers fetch origin refs/pull/56/head
git -C drivers checkout -b mirror 979c28617d54e9ca1e6b9d357e1a8968a828fca3
mkdir -p ~/omts-mirror
git -C drivers bundle create ~/omts-mirror/drivers.bundle mirror
# or the files of the tree (not `git archive`, which can rewrite files):
tar -C drivers --exclude=.git -czf ~/omts-mirror/drivers.tar.gz .

DRIVERS_MIRROR=~/omts-mirror services/realsense_driver/build_image.sh
```

Or push the commit to a branch of a fork you control and build with
`--build-arg DRIVERS_REPO=<fork url>`; the commit and tree hash are checked
all the same. The mirror is used only when the fetch from `DRIVERS_REPO`
fails. If the PR is merged upstream, repin to the merge commit and recompute
the tree hash. (The tree hash algorithm was extended on 2026-12-17 to cover
modes and symlink targets; the commit has none of either that matters beyond the
executable bit of some scripts, and the old and new algorithms were both
recomputed on a fresh fetch of the pinned commit: old `a5f874ac...` reproduced,
new `d00f859d...` pinned. The new function gave one hash for the checkout, a
`git archive` extract and an extract made with umask 077, and refused a nested
`.git`; it was not run inside the image. The fetch, the bundle and the tarball paths, and the hash
failure, were tested with `fetch_sources.sh` outside the image; the
`build_image.sh` mirror option, a docker `--build-context`, was not run.)

## Licences

The sources built here are Apache-2.0: intrinsic-ros-camera-drivers, sdk-ros,
ros2/rmw_zenoh and intrinsic-core (checked in each `LICENSE` and, for the
first three, with the GitHub API), and so are the patches, whose headers say
where each comes from (the rmw_zenoh one is based on `codebot/rmw_zenoh`
`05cdda05`, also Apache-2.0). The image keeps, in
`/usr/share/doc/realsense_driver/`: `licenses/<source>/` with the `LICENSE`,
`NOTICE` and `AUTHORS` files of each fetched source and of the packages used from
it, `patches/` with the patches, and `SOURCES.txt`. Nothing is claimed beyond
that: Ubuntu, ROS, librealsense, OpenCV and the other apt packages carry their
own licence texts in the image's `/usr/share/doc/<package>` as their packages
ship them, and no more was done about them here (they are not reviewed, and a
bundle of this image is a redistribution of them).

## How it differs from the PR's image

The PR's `flowstate_realsense/flowstate/Dockerfile.flowstate_service`, built
with its `build_service_bundle.sh`:

| | PR #56 | This image |
| :--- | :--- | :--- |
| Base | `ros:jazzy-ros-core` (Ubuntu 24.04), five stages; the result stage keeps only runtime packages | `ros:lyrical` (Ubuntu 26.04) by digest, one stage with the build tools |
| Sources | Copied from a local colcon workspace (`ADD src/...`), at whatever is checked out | Fetched from GitHub at pinned, checked commits; the patches live in this repo |
| `rmw_zenoh_cpp` | The fork `codebot/rmw_zenoh` `05cdda05` (Jazzy line, zenoh-c 1.8.0), which reads the old attachment format | Release 0.10.6 with a reworked version of that change as a patch, built against Lyrical's zenoh-c |
| `flowstate_service` | Linked against `intrinsic_sdk_ros`, compiled from source with its vendored gRPC chain; hours without the private `core-underlay` image | The same source linked against plain protobuf (`flowstate_service_protobuf.patch`); seconds |
| librealsense, `realsense2_camera` | Jazzy's apt packages | Lyrical's apt packages |
| Driver code | PR head | PR head plus the Lyrical build fixes and a shutdown fix (`flowstate_realsense_lyrical.patch`) |
| Image root | Also holds `service_manifest.binarypb`, `default_config.binarypb` and `parameter-descriptor-set.proto.bin` | Not copied; `inbuild` takes them as arguments |
| Bundle tool | `docker buildx`, then an `inbuild` binary downloaded from the SDK release that sdk-ros names | `podman` or `docker` (only docker tested), then `inbuild` built by Bazel from the repo's intrinsic-core (`@intrinsic-core//intrinsic_sdk/intrinsic/tools/inbuild`) |
| Build time | Hours (the `core_underlay` stage) | about 10 to 17 minutes cold (see "Build"), not 3 minutes |
| Asset id | `ai.intrinsic.realsense_driver` | `ai.omts.realsense_driver` |
| Entry point, environment, default config | | The same |

Unchanged in behaviour: the services it serves, the sensor ids (1 rgb,
2 depth aligned to colour in metres, 3 and 4 infrared), and the config. The one
behaviour change in the driver code is the shutdown fix, below.

### The patches (four)

| Patch | On | What |
| :--- | :--- | :--- |
| `rmw_zenoh_old_attachment_format.patch` | ros2/rmw_zenoh 0.10.6 | Reads the old 77-byte attachment format the platform sends (each field preceded by its name) as well as the new 33-byte one; it still sends the new one. Based on `codebot/rmw_zenoh` `05cdda05`, but where that left the gid uninitialised and the sequence number 0 on an unrecognised buffer (so the service and client checks `sequence_number < 0` passed) and threw out of zenoh's C callbacks on a corrupt one, an attachment that cannot be parsed now has sequence number -1: the service and client take paths reject it, the subscription callbacks drop the sample, nothing throws, and the log line is printed for the 1st, 2nd, 4th... failure only. The old format is recognised by its 16-byte prefix, not by length; the new one by length of at least 33 bytes. Without the patch the driver aborts on the camera service's first query (`Incorrect sequence size`). |
| `flowstate_realsense_lyrical.patch` | PR #56 head | Lyrical removed `ament_target_dependencies`; `-fPIC` on the static helpers library, which is linked into a shared one; installs `libflowstate_realsense.so`, which `spawner_node` needs; and the shutdown fix below. |
| `flowstate_service_protobuf.patch` | PR #56 head | When `intrinsic_sdk_ros` is missing and `FLOWSTATE_SERVICE_PROTO_DIR` is set, builds `flowstate_service` against plain protobuf and installs `realsense_driver_protos.desc`. The upstream path is unchanged. |
| `flowstate_realsense_asset_id.patch` | PR #56 head | The manifest's package `ai.omts` and vendor name. |

Known limit of the rmw patch (not changed, not tested): a rejected attachment
may still end the executor's `spin()` inside rclcpp (this is from memory of
rclcpp, not observed), in which case the adapter node stops and the service
restarts it; and its log line goes quiet under a steady stream of bad packets
(1st, 2nd, 4th... only).
Each patch starts with a header: provenance, what it applies to, licence.

### The shutdown fix

Without a fix the PR's adapter segfaulted on every exit in the container,
on Lyrical (whether it does on Jazzy was not tried). `StopDriver()` now drops
everything that came from the vendor node before `class_loader` unloads
`realsense2_camera` (`dlclose`): the cached `CameraInfo` and `Image` of each
stream and this node's subscriptions with their queued messages. It also runs
when the liveness timeout ends the node, which the spawner then re-creates, so
the cached streams are not needed after it. The root cause is **not proven**:
the working theory is that objects whose code or control blocks live in the
library are freed after it is unmapped. Dropping the images alone stopped the
crash when the fix was first made on the D415; the rest of this change (the
`CameraInfo` and subscriptions) follows the same reasoning and has not been run
against a camera. There is no regression test: a C++ test needs a RealSense
device or a mock of the vendor node, which is not worth it here. What was
exercised for this review is, without a camera, that the patched code compiles
and that the service starts and stops (see "Tests"); `AdapterNode` is created
only for a discovered device, so `StopDriver()` itself was not run.

### Known differences to watch

* **apt versions are not pinned.** A rebuild picks up whatever Lyrical ships
  that day (the rclcpp of the 2026-12-10 build was 32.0.3, a few days later
  32.0.4). The versions of a given image are in its `apt-packages.txt`. The
  image already differs from the host workspace, which has librealsense 2.58.4
  and zenoh-c 1.8.0.
* **`rmw_zenoh_cpp` source and zenoh vendor differ in version.** Lyrical's apt
  has `rmw_zenoh_cpp` and `zenoh_cpp_vendor` 0.10.8; this image builds the 0.10.6
  source (pinned by commit, as the release the platform side was tried with)
  against the vendor package's 0.10.8 (zenoh-c 1.10.1) and installs it in the
  overlay. Lyrical's own `rmw_zenoh_cpp` is not installed in the image, so
  the overlay shadows nothing (the vendor package is). It compiles and links (the build
  verifies that), and it worked with this cluster on 2026-12-10; matching the
  versions (the 0.10.8 tag, if the patch applies, or building the vendor too)
  would be safer and was not tried.
* **Size.** One stage with `-dev` packages and compilers. Most of the size is
  OpenCV's development packages and what they pull in (VTK, LLVM, Mesa), which
  `realsense2_camera` brings in through `cv_bridge`; at run time it needs only
  the libraries. A runtime stage would bring it near the Orbbec driver's 695 MB.
* **`colcon` order.** `rmw_zenoh_cpp` is built in its own `colcon` run first.
  In one run, the other packages' CMake needs it installed (it is the
  `RMW_IMPLEMENTATION`) without depending on it, and failed depending on timing.
* **Leftovers.** The PR's Dockerfile and build script are no longer copied to
  `/ws/protos/flowstate/`; the patches are kept for provenance under
  `/usr/share/doc/realsense_driver/patches/` (with `SOURCES.txt` and the licences),
  and the fetch script is not left in a layer.

## Architectures

The image is not x86-64 only, as an earlier version of this README said.
Nothing in the Dockerfile, the scripts, the patches or the bundle step is x86-64
specific: no architecture-named paths, and `inbuild` has no platform handling (`--oci_image` takes the archive
as it is); and the base image `ros:lyrical` has a `linux/arm64/v8` manifest in
the pinned index (checked with `docker buildx imagetools inspect`).
`build_image.sh` takes `PLATFORM=linux/arm64`, which it passes to the engine as
`--platform`. Checked against the arm64 package indexes
(`packages.ros.org/ros2/ubuntu` `resolute` and `ports.ubuntu.com`,
resolute, -updates and -security, main and universe), on 2026-12-15:
`ros-lyrical-librealsense2`, `ros-lyrical-realsense2-camera`,
`ros-lyrical-zenoh-cpp-vendor` (all the same versions as amd64),
`ros-lyrical-ament-cmake-vendor-package`, `libabsl-dev`, `libprotobuf-dev`,
`protobuf-compiler` and 434 of the 437 packages the amd64 image installs on
top of the base image exist for arm64. The other three, `libpsm2-2`, `libvpl2` and
`libze1`, are x86-only Intel libraries that amd64 packages (`libavcodec62`,
`libopenmpi40`, `libhwloc-plugins`) depend on; the arm64 `libavcodec62` does
not list `libvpl2`. **Not verified:** that an arm64 image builds or runs. There is
no emulation on the development host (no qemu binfmt), so
`docker buildx build --platform linux/arm64` was not run, and no arm64
machine was available. Also not checked: that Intrinsic's platform accepts the
bundle on an arm64 (Jetson) cluster, and that `librealsense`'s V4L2 backend
works on a Jetson kernel (JetPack kernels have needed UVC/metadata patches, or
librealsense's RSUSB backend, for RealSense cameras; the privileged
V4L2 route here was proven only on an x86-64 host).

## Build

```bash
services/realsense_driver/build_image.sh
# -> localhost/realsense_driver:latest and :<drivers commit>-<hash>
services/realsense_driver/build_bundle.sh [output dir]
# -> ~/.cache/omts/realsense_driver/realsense_driver.bundle.tar and .sha256
```

Without an output dir argument, `build_bundle.sh` writes to
`$XDG_CACHE_HOME/omts/realsense_driver` when `XDG_CACHE_HOME` is set, else to
`~/.cache/omts/realsense_driver`.

Both use podman if installed, else docker (`CONTAINER_ENGINE=podman|docker`
overrides it). Only docker (29) was tested; podman was not (it may need 4.2 or
newer for the Dockerfile's `RUN --mount=type=bind,from=` and `--build-context`). Prerequisites: the container engine, network (GitHub, the Ubuntu
and ROS apt mirrors, docker.io; about 3 GB of disk for the image, a 934 MB export with docker), and for
`build_bundle.sh` Bazel (it builds `inbuild` from the repo's intrinsic-core, so
the first run also downloads that) and the same space again for the export,
which is put under the output directory and deleted.

Observed (docker 29, this host, amd64, empty build cache apart from the base
image): `apt`/`rosdep` install 5.5 to 12 minutes (two runs; it downloads about 1.5 GB, VTK, LLVM and Mesa among it), fetching and patching the sources 5 to 7 seconds, `colcon` 3.8 minutes (`rmw_zenoh_cpp` 1 min 55 s, then `snapshot_interfaces` 20 s, `flowstate_realsense` 36 s), so 10 to 17 minutes in total with the base image pull; a rebuild with only the last layer changed took one second; `build_bundle.sh` 6 minutes the first time, almost all of it the Bazel build of `inbuild` (about 3,100 actions), the export and packaging a few seconds. The "about 3 minutes" of an earlier version of this
text was the compile of the five packages and the build with a warm cache; it
excluded the base image pull, `apt`/`rosdep` (the bulk) and, as measured here,
the single-package `rmw_zenoh_cpp` compile, which alone takes about 2 minutes.

## Tests

Done on 2026-12-15 with docker 29 on an x86-64 host with no RealSense attached
and no podman (the scripts accept `CONTAINER_ENGINE`):

* The image built from the pinned base image and sources; all four patches
  applied (`git apply` on clean checkouts of the pinned commits) and compiled
  (the `colcon` run builds `rmw_zenoh_cpp`, `flowstate_camera_common`,
  `flowstate_realsense` including the patched `adapter_node.cc`, and
  `flowstate_service`).
* The attachment parser of the rmw patch, compiled with the image's
  zenoh-cpp and run: a new-style attachment (33 bytes) and an old-style one
  (77 bytes) round-trip; a wrong field name, a truncated buffer, a corrupt
  string length, a 3-byte and an empty buffer give sequence number -1, nothing
  uninitialised and no exception; a new-style buffer with trailing bytes is
  accepted. The test program is not kept in the repo.
* `fetch_sources.sh` outside the image: the fetch path, a wrong tree hash, a wrong
  tag commit and a wrong proto hash all failing closed, the `drivers.bundle`
  and `drivers.tar.gz` fallbacks, and no mirror. (`build_image.sh`'s
  `DRIVERS_MIRROR`, the docker `--build-context`, was not run.)
* The container starts and stops: `flowstate_service` reads a runtime config
  (the one `run_on_host.sh` makes), logs the zenoh router warning (none was
  reachable: it was run on a bridge network, not the host's, so as not to touch
  the cluster's router), "Spinning spawner", and with no device does not create
  an adapter node; it exits with code 0 on SIGTERM (`docker stop`, 3.7 s) and
  on SIGINT, logging "Camera SpawnerNode shutdown complete". `run_on_host.sh`
  (host network, privileged, with a dead zenoh endpoint) does the same, and
  rejects a quote in `SERIALS` or `ZENOH_ENDPOINT`.
* `build_bundle.sh` produced a bundle whose `service_manifest.binarypb` holds
  `ai.omts`, `realsense_driver`, the OMTS vendor name and the `/dev/bus/usb` volume,
  and not `ai.intrinsic`; and `bazel build --nobuild //:perception_check_solution
  --//:camera=realsense --//:realsense_driver --repo_env=REALSENSE_DRIVER_BUNDLE=<bundle>`
  analyses successfully.
* `shellcheck` (all optional checks), `hadolint` (clean) and `bash -n`, via
  their docker images.

Not done: anything with a camera (so `AdapterNode`, `StopDriver()` and the
snapshot services did not run, and the shutdown fix is unexercised beyond
compiling); installing the bundle in a cluster (so whether the platform accepts
the OCI archive that `docker save` writes, instead of the podman
docker-archive of the 2026-12-10 bundle, is not known); podman; any arm64 run.

## Your camera's serial

`configs/perception_check/realsense_device_config.textproto` carries the
serial of the D415 this was developed with. Replace `device_id` with yours
(`rs-enumerate-devices -s`, or the camera's label) before deploying
`perception_check_solution`; with another serial the camera is never found.

## Run on the host (outside the cluster)

As the cluster would run it (host network, privileged, a runtime config with the
serials), with nothing else holding the camera:

```bash
SERIALS="<your D415 serial>" services/realsense_driver/run_on_host.sh
```

`SERIALS` (each `[A-Za-z0-9_-]+`) and `ZENOH_ENDPOINT` (`tcp/<host>:<port>`;
`udp/<host>:<port>` is accepted too) are checked before use, and the script stops with a message otherwise. It reaches
the cluster's zenoh router at `localhost:17447` (the image's default, the
`zenoh-router-host` service); `ZENOH_ENDPOINT` overrides it. Then `bazel run
//research/tools:capture_camera` (with the flags of the deployed
`perception_check_solution`) captures through the cluster.

To estimate poses as well, deploy `perception_check_solution` with
`--//:perception_models` (and `--repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR`):
the estimator's config names the three model assets, and the service does not
start with a model dependency unresolved (from the comment in
`configs/perception_check/nvidia_pose_estimator_config.textproto`; not
re-checked on a cluster with the current config, UNVERIFIED).
`estimate_box --symmetry N` folds only turns about the object's own z axis
(`research/tools/box_pose.py`, `nearest_symmetric`), not a cube's symmetry
about x or y.
