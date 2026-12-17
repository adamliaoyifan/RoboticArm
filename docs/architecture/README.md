# Architecture

Normative architecture for this workspace. Unlike `plans/` (what we intend to
build) and `status/` (what we measured), the documents here define **how code
must be structured**. A change that contradicts them is a defect, not a style
preference.

Current product route orientation: [`docs/CONTEXT.md`](../CONTEXT.md).
Completed calibration, YOLO, platform-free, migration, OCC, loading and
packing-search plans are under [`docs/archive/plans/`](../archive/plans/README.md)
and are not a current contract. Historical dual-machine hardware notes live in
[`docs/archive/hardware/`](../archive/hardware/); current device references are
[`docs/hardware/README.md`](../hardware/README.md) and
[eef_sensor_frames.md](eef_sensor_frames.md).

- [Workspace layout](workspace_layout.md): source owners, generated outputs,
  third-party dependencies and historical installation boundaries.
- [Local artifacts](local_artifacts.md): what stays in git, and which install
  prefixes are historical.
- [Collision policy](collision_policy.md): shared geometric contact tolerance and separate support/unknown/control rules.
- [Connection backends](connection_backends.md): V2/V3 connection services,
  EIT* production selection, and experimental graph reuse.
- [Measured C++ decisions in simulation](live_decision.md) covers opt-in
  profiles, vertical policy and adoption through PrepareJointOperationV2.
- [C++ joint decision core](cpp_joint_decision.md) covers offline qualification,
  frame ownership, deadlines and pinned certification.
- [Regression closure and acceptance tools](validation.md): recurring repair
  boundaries, official-command controls and evidence reuse limits.
- [Perception module architecture](perception_architecture.md): algorithm
  classes versus ROS nodes, state ownership, output contracts.
- [Sensor data pipeline](sensor_data_pipeline.md): per-frame data structures,
  multi-rate alignment, buffering, the `SyncedObservation` snapshot.
- [Pickup and recording](pickup_recording.md) defines request identity,
  in-process delivery, continuous and emergency-stop bags, exact local records
  and the boundary between Orin and the planning host.
- [EEF sensor frames](eef_sensor_frames.md): canonical D555 + Mid-360S TF
  tree, locked joints, and D555 167×42×48 mm housing.
- [Motion compensation](motion_compensation.md): eye-in-hand 6DOF deskew for
  depth and Livox Mid-360 point clouds.
- [Container geometry](container_geometry.md): authoritative usable-space hull,
  descriptor/hash identity, and exact clipped geometry semantics.
- [Frame contracts](frame_contracts.md): staged v2 interface inventory, strict
  offline checks and geometric comparison cases; live migration is gated
  separately and is not implied by an offline pass.
- [Cargo grid](cargo_grid.md): shared configurable OCC/surface resolution, single owner and precision semantics.
- [Placement](placement.md): live candidate generation, stacking on known
  support, flatten-first scoring, occupancy-aware place motion, and how
  the solver reads `surface_2d`.
- [G7 replay and read-only review](../diagrams/g7-r1948.svg) shows the offline scoring boundary and the separate first-box study. See the [replay guide](../../scripts/g10_planes/README.md).
- [Placement prior](placement_prior.md): read-only snapshot ownership, grasp
  binding, native rigid-tool screening and adoption boundaries.
- [Planning route ownership](../../src/luggage_planning/README.md): whole-operation,
  independent pickup/read-only planning, candidate prior and atlas package boundaries and actual entries.
- [Real-scenario packing](real_scenario.md): no successive perfect priors;
  occupancy and box size from perception; defect catalog `RS-1` .. `RS-27`.
- [Privilege boundary](privilege_boundary.md): chain modules read measured
  geometry only; GT lives behind pull services for eval/physics/fixtures/viz.
- [Production orchestration](production_orchestration.md): operator
  authorization, ROS-free state/effect contracts, request-ID correlation, and
  exploration boundaries.

## Enforcement

Short, machine-facing versions of these rules live in `.cursor/rules/` and are
injected into every agent session:

| Rule | Scope | Enforces |
|---|---|---|
| `ros2-node-structure.mdc` | `src/**/*.py` | [perception_architecture.md](perception_architecture.md) |
| `perception-data-pipeline.mdc` | `luggage_perception`, `luggage_planning` | [sensor_data_pipeline.md](sensor_data_pipeline.md) |
| `sensor-frames-and-timing.mdc` | perception, description, gazebo | [motion_compensation.md](motion_compensation.md), [eef_sensor_frames.md](eef_sensor_frames.md) |
| `container-geometry.mdc` | description, perception, packing, planning, bringup, gazebo | [container_geometry.md](container_geometry.md) |
| `placement.mdc` | packing, perception cargo map, gazebo place eval | [placement.md](placement.md) |
| `real-scenario.mdc` | packing, perception, planning, gazebo, bringup | [real_scenario.md](real_scenario.md) |
| `production-orchestration.mdc` | planning, bringup, msgs, gazebo | [production_orchestration.md](production_orchestration.md) |

The rule files carry only the hard "must / must not" lines. Rationale, tables,
sizing numbers, and vendor protocol details stay here. When the two disagree,
these documents win and the rule file is the bug.

Spatial observation/prior ownership: [observation_priors.md](observation_priors.md).

## Changing these documents

1. Update the document first, in the same change that updates code.
2. Update the matching `.cursor/rules/*.mdc` if a must-rule changed.
3. Record measured evidence in `status/`, not here. This directory states
   intent and contracts; it does not log test runs.

## Known deviations

Existing code predates these documents. The deviations below are **tracked
exceptions**, not precedent. New code must not copy them, and any change that
touches these files should move them toward compliance. This inventory is not
the active production route description; prefer
[production_orchestration.md](production_orchestration.md),
[placement.md](placement.md), and [cargo_grid.md](cargo_grid.md) for current
behavior. Some rows (for example legacy cartesian place motion) may lag the
joint-operation path and remain open defects until closed with evidence.

| Deviation | Location | Target |
|---|---|---|
| `SemanticSegmenter.segment()` takes no stamp, returns no frame, and exposes `instance_map` as an internal reference | [semantic_segmenter.py](../../src/luggage_perception/luggage_perception/semantic_segmenter.py) | `update(rgb, stamp, frame_id)` + `copy_output()` |
| Mid-360 URDF has `livox_frame` / `livox_imu_frame`; sim publishes a raster `gpu_lidar` on `/livox/lidar` with no per-point times (`deskewed=false`). Real driver is `mid360.launch.py`. Preprocessor still does not attach lidar until deskew exists. | [eef_sensor_mount.urdf.xacro](../../src/luggage_description/urdf/eef_sensor_mount.urdf.xacro) | per-point deskew, then `enable_lidar_output` |
| Wrist camera visual/collision is D555 167×42×48 mm, but Gazebo still uses the historical D435 `rgbd_camera` FOV plugin on `camera_link`. | [realsense_d435.urdf.xacro](../../src/luggage_description/urdf/realsense_d435.urdf.xacro) | D555 sim camera, or keep the deviation explicit |
| Algorithm class imports `rospy` and implements a latest-TF fallback, both forbidden | [robot_self_point_filter.py](../../src/luggage_perception/luggage_perception/robot_self_point_filter.py) `_lookup_transform` | node resolves transforms at the data stamp and passes them in; delete `allow_latest_tf_fallback` |
| Algorithm class builds `Marker` / `ColorRGBA` via deferred imports | [cargo_volume_mapper.py](../../src/luggage_perception/luggage_perception/cargo_volume_mapper.py) | return geometry; assemble messages in the node |
| Humble `cargo_volume_mapper_node` integrates settled untracked cargo views; planned `AddPlacedBox` remains a `SOURCE_GEOMETRY` lock, and no production orchestrator calls `IntegrateCargoView` (`RS-2`, `RS-7`). | [cargo_volume_mapper_node.py](../../src/luggage_perception/scripts/cargo_volume_mapper_node.py) | measured/verify-gated commit; production caller |
| Successive perfect priors in packing: planned-slot occupancy, no Humble verify (`RS-2` .. `RS-7`, `RS-10`, `RS-13`) | [real_scenario.md](real_scenario.md) | DetectLuggage then pick only on MEASURED_SUPPORT, then depth-updated map then measured/verify-gated commit |
| Place motion cartesian/OMPL checks MoveIt URDF and scene boxes only; no occupancy query, no scored multi-path set (`RS-27`) | [motion_executor.py](../../src/luggage_planning/luggage_planning/motion/motion_executor.py) | Occupancy-aware candidate paths plus dimension/safety/efficiency selector |
| Planning utilities build `geometry_msgs` types via deferred imports | `vacuum_attach_utils.py`, `container_aim_utils.py` in `luggage_planning` | return tuples; convert in the node |
| Unported `rospy` files sit directly in `scripts/`, not only in `scripts/ros1_reference/` | `luggage_planning` (16), `luggage_packing` (2), `luggage_bringup` (COLCON_IGNORE) | reference only; identify by absence from `install(PROGRAMS ...)` |
