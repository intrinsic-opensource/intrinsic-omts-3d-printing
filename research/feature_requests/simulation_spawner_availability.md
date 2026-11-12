# Feature request: an open-source object spawner, so `create_object` works on a source-built cluster

**Title:** `create_object` cannot add a part to a running simulation on a local
cluster: the spawner service is not in intrinsic-core

**Component:** `create_object` skill, `intrinsic_proto.simulation.Spawner`,
Gazebo simulator service

**Version:** intrinsic-core 20261022.0, local (source-built) cluster, simulation only

## Problem

The documented way to add a part to a running simulated cell is to install it as
a scene object asset and create it with the `create_object` skill. The skill's
manifest requires a service with the id `ai.intrinsic.spawner`. intrinsic-core
contains the skill, the `Spawner` proto and Gazebo's spawner plugin, but no
implementation of that service. No cluster we have has it installed, and we found
no way to install it on a local cluster.

Without the spawner, the skill does not fail. We ran it on a local cluster with
no spawner installed, on an installed scene object asset, and checked the belief
world and Gazebo afterwards:

| `create_in_world` | Belief world | Simulation | Reported |
| --- | --- | --- | --- |
| `BELIEF_AND_SIM` | object created | not created | success |
| `SIM` | nothing created | not created | success |

The code explains it: with no spawner it logs "No spawner dependency provided,
skipping create in sim" and carries on (`create_object.cc`; we did not capture
the log line itself).

The simulator also does not expose the public `Spawner` service: calling
`intrinsic_proto.simulation.Spawner/SpawnObject` through the ingress returned
`UNIMPLEMENTED`. The simulator manifest exposes only `SimulatorControlService`
and `GazeboService`.

## Use case

Printer tending in simulation (a robot arm and a 3D printer). Every print job
brings a new part model, which has to appear in the running cell without a
redeploy. A redeploy removes runtime-installed assets and registrations, and
rebuilding the simulation's world (`apply_scene_updates --reset_sim`) is the only
other way to get a new part into the simulation.

## Requested

Make the spawner available to source-built clusters, in either of two ways:

1. **Open the existing service.** Release the spawner (the "Basic Object Spawner"
   in the Flowstate documentation) in intrinsic-core, or publish its asset id and
   version with install steps for a local cluster, so that `create_object` works
   as documented.
2. **An open-source equivalent in intrinsic-core.** If the existing service
   cannot be opened, provide an open-source implementation of the `Spawner`
   service in intrinsic-core, backed by Gazebo's spawner plugin and exposed
   through the simulator manifest, so that the public `Spawner` API answers on a
   local cluster.

Either way, `create_object` should report an error when the spawner is missing
instead of succeeding without creating anything in the simulation.

## What we verified, and how

- The skill, the proto and the plugin exist, and the implementation does not:
  read in intrinsic-core 20261022.0.
- The skill succeeds without a spawner, as in the table above: run on a local
  cluster (one run per mode).
- The ingress `UNIMPLEMENTED` reply: run on a local cluster.
- Not verified: the catalog (`inctl asset list_released` needs an organisation we
  do not have), the spawner asset's version history, and the Flowstate
  documentation and release notes, whose pages would not load for us (we saw only
  search summaries).
