# Core Domain Models & Configuration (`src/core/`)

SDK-independent domain representations, infeed acquisition strategies, and
strict YAML configuration dataclasses for OMTS workcells.

## Modules

| Module | Key Symbols | Description |
| :--- | :--- | :--- |
| [`config.py`](config.py) | `AppConfig`, `RobotConfig`, `GripperConfig`, `MachineConfig`, `VisionConfig`, `FramesConfig`, `CycleConfig`, `GraspConfig`, `load_app_config` | Frozen configuration dataclasses and fail-loud YAML loader. Validates all required cell parameters before connecting to hardware. `GraspConfig` selects the grasp planning backend (`cuboid_center` or `moveit`) plus the MoveIt tuning, and defaults to `cuboid_center`, so the section may be omitted. `DoorConfig` / `DoorMarkerConfig` hold the optional `door:` section (printer door opening, reBot cell only; `None` elsewhere); they reject wrong YAML types, unknown marker keys, non-finite numbers, arc steps above 10 deg (`DOOR_MAX_STEP_DEG`, as the arc skill), a `hinge_closed_q` below `radians(target_deg)`, and `look_joints_fallbacks` (optional extra look poses) of another length than `look_joints` or not all different. |
| [`door.py`](door.py) | `theta_to_q`, `q_to_theta`, `point_in_printer`, `marker_in_printer`, `HINGE_IN_PRINTER`, `MARKERS`, `KNOB_POS` | The printer door's geometry (math only): door angle theta (0 closed, 180 open) against the SDF joint q = pi - theta, the hinge, the design G handle and its ArUco marker plate in the printer frame at any theta. Simulation model; real-printer dimensions unverified (`research/HANDOFF.md` 5f; the pane runs into the right wall from 136.3 deg (q 0.762), unresolved). |
| [`infeed.py`](infeed.py) | `InfeedStrategy`, `PerceptionInfeedStrategy`, `GridInfeedStrategy` | Strategy pattern encapsulating part localization via 3D vision pose estimation (`PERCEPTION`) or deterministic row/column indexing (`GRID`). |
| [`tray.py`](tray.py) | `Tray`, `TraySlot` | N × M pallet grid model with row-major slot lookup and metric pitch coordinate calculation (`get_slot_relative_pose`). |
| [`workpiece.py`](workpiece.py) | `Workpiece` | Lifecycle tracking (`RAW` → `DETECTED` → `IN_TRANSIT` → `IN_MACHINE` → `MACHINED` → `INSPECTED_OK` / `REJECTED`) and grasp metadata for individual parts. |
| [`workcell.py`](workcell.py) | `WorkcellState` | Cell-level runtime state tracker (active workpiece, fixture/door state, completed/failed cycle counters, and cycle duration timing). |
| [`types.py`](types.py) | `PartState`, `SlotState`, `InfeedMode`, `GraspPlannerType`, `SimulationMode`, `FixtureState`, `MachineDoorState`, `Pose3D`, `JointPosition` | Core enumerations and immutable geometric primitives (`Pose3D`, `JointPosition`). |

## Design Invariants

* **Zero Intrinsic SDK Dependencies**: `src/core/` does not import
  `intrinsic.*` protos or gRPC stubs, keeping domain logic fast and testable
  in isolation.
* **Strict Configuration Validation**: `load_app_config()` raises `KeyError`
  immediately if any required field is omitted from `app_config.yaml`. Optional
  subsystems (such as `machine: MachineConfig | None`) are explicitly typed.
