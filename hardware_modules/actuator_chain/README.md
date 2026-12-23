# actuator_chain ICON hardware module

The ICON hardware module that drives the real Seeed reBot B601-RS (seven
RobStride motors on one CAN bus) through the `actuator_chain` library
(`open-actuator/strang_prototype`, checked out next to this repository as
`../actuator_chain`). One image serves any chain; the chain itself comes from
the instance's config.

Plan and status: [`research/REAL_ARM_HANDOFF.md`](../../research/REAL_ARM_HANDOFF.md).

## Origin

Copied from `strang_prototype_icon` (the `icon_teleop` repository),
`hardware_modules/actuator_chain/` at commit
`95cb7415d8cddda14999f3f915bc2654adb20c21`, under the MIT License
([`License.md`](License.md), Tim Flichy). `hwm_main.cpp`, `realtime_cores.hpp`,
`realtime_cores_test.cpp` and `standalone_hardware_module_config.proto` are
unchanged. `BUILD` differs only in the base image: Core's pinned
`@distroless_base` with `dumb-init`, the recipe of Core's own C++ base image,
in place of strang's own `distroless/cc` pull.

## Build

The library is a manual checkout: clone `open-actuator/strang_prototype`
(private) next to this repository as `actuator_chain`, then build from the
repository's root with `--config=rebot_real` (`.bazelrc`: it overrides the
`actuator_chain` module with `../actuator_chain` and sets
`--//:rebot_hardware=real`):

```bash
bazel build --config=rebot_real //hardware_modules/actuator_chain:ac_icon_hwm_image
bazel test --config=rebot_real //hardware_modules/actuator_chain:realtime_cores_test
```

Without it, `actuator_chain` resolves to an in-repo stub
([`third_party/actuator_chain_stub`](../../third_party/actuator_chain_stub/README.md)),
so a checkout without the library, CI included, resolves and analyses every
target (`bazel build --nobuild //...`); building anything that needs the library
fails with a message saying how to build the real one.

## Use in the reBot cell

`--//:rebot_hardware=real` makes this image the real-mode image of the reBot
arm device (`models/rebot_b601_rs/BUILD`), configured with one specific arm's
calibration (`configs/rebot/real_arm/`). The default (simulation) build doesn't
reference it.
