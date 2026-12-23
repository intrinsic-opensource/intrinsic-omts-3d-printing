# actuator_chain stub

A stand-in for the actuator_chain library (`open-actuator/strang_prototype`, a
private repository) that `//hardware_modules/actuator_chain` builds on. The
root `MODULE.bazel` points the `actuator_chain` module here, so a checkout
without the library, CI included, resolves and analyses every target.

It has the two targets the hardware module uses, `@actuator_chain` and
`@actuator_chain//icon:chain_hardware_module`. Building either fails with a
message saying how to build the real one: clone the library next to this
repository as `../actuator_chain` and build from the repository's root with
`--config=rebot_real` (`.bazelrc`), which overrides the module with that
checkout (`--override_module`) and selects the real arm
(`--//:rebot_hardware=real`). Nothing else uses it.

`.bazelignore` lists this directory: it is a module of its own, loaded only
through the override, not a package of this repository.
