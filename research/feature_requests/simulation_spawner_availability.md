# Adding a part to a running simulation: the spawner isn't in the open-source release

**The short version.** Intrinsic's documented way to add a part to a running
simulated cell is to install it as a scene object and create it with the
`create_object` skill. That skill needs a "spawner" service. The skill is in
intrinsic-core; the spawner isn't, and we couldn't find how to get it for a
local, source-built setup. Without it, the skill still reports success.

**What we were doing.** OMTS printer tending in simulation (a reBot arm and a
Prusa printer). Every print job brings a new part model, so a new part has to
appear in the running cell, ideally without a redeploy.

**What we found**

- The skill's manifest says it requires an `ai.intrinsic.spawner` service.
  Flowstate's docs call it the "Basic Object Spawner" (we only saw search
  summaries: the docs pages wouldn't load for us).
- intrinsic-core has the skill, the proto and Gazebo's plugin, but not that
  service. Our cluster has none installed, and we found no install path for a
  local cluster. We haven't tried the catalog (`inctl asset list_released` needs
  an org).
- Reading the code, a missing spawner is only a log line. With
  `BELIEF_AND_SIM` you get the object in the belief world and nothing in the
  simulation; with `SIM` you get nothing at all. Both report success. (Read, not
  run.)
- The simulator doesn't expose the public Spawner: calling it through the
  ingress returned UNIMPLEMENTED.
- The interface has no version in its package name and has changed: the 1.29
  release notes (March 2026) mention a breaking change in how spawned objects
  are named.

**What we do meanwhile.** Our import tool calls Gazebo's own internal spawner on
the simulator's pod. A part appeared on the printer's bed with no world rebuild.
But it isn't a supported interface, it can only add (a name that already exists
fails), and a part can't be removed or moved without a reset. A reset leaves a
connected Gazebo viewer drawing stale entities, which we wrote up separately
(`gazebo_viewer_reload.md`).

**What we'd like to ask**

1. Where do we get the Basic Object Spawner for a local cluster: asset ID,
   version and install steps? Or could it ship in intrinsic-core?
2. Could `create_object` fail when the spawner is missing, instead of succeeding
   quietly?
3. Is calling Gazebo's internal spawner directly acceptable for now, or is there
   a supported way to add, move and remove a part in a running simulation?
4. How stable is `intrinsic_proto.simulation.Spawner`? A breaking change landed
   in 1.29 and the package has no version.

**How sure we are.** The code claims come from reading intrinsic-core 20261022.0.
The direct spawn and the UNIMPLEMENTED reply we tested on a local cluster. The
documentation and release-note claims are second-hand. Fuller notes are in
`research/HANDOFF.md`, step 4h.
