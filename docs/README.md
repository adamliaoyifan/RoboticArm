# Elfin Humble Workspace Documentation

Working documentation for the Elfin S20 luggage loading cell (ROS 2 Humble).

## Start here

Read [CONTEXT.md](CONTEXT.md) for the current route, then the
[architecture index](architecture/README.md) and
[production orchestration contract](architecture/production_orchestration.md)
for state ownership and authorization. Source code, installed artifacts and
recorded run evidence have separate revisions; a document describing an
implemented interface is not proof of runtime qualification.

The packing route observes the real box and selected map, prepares a complete
pick/carry/place plan, then executes that retained plan through the existing
motion owner with fresh-map/native revalidation. Proposal ranking never grants
motion permission. Launch alone does not authorize a loading cycle.

Preparation gives depth regions bounded turns from deep to shallow, with separate
placement/native/branch credits. A certified solution can be retained while a
bounded extra sweep looks for a better layout; latest-state validation still gates
issuance. Search exhaustion is distinct from container capacity. See the
[placement policy](architecture/placement.md) for ownership and budget semantics.

| Need | Current entry / owner | Read next |
|---|---|---|
| Simulation packing | `luggage_gazebo/sim_world.launch.py`; default profile selects `joint_operation`, O/`observer`, LiDAR occupancy. RGB-D stays on for pickup | [Simulation package](../src/luggage_gazebo/README.md), [profile](../src/luggage_gazebo/config/joint_operation.profile.yaml) |
| Real-cell packing | `luggage_planning/hardware_packing.launch.py`; complete-operation preparation and bound execution | [Production build/run guide](../scripts/production/README.md), [planning ownership](../src/luggage_planning/README.md) |
| Independent pickup/debug | `hardware_pick.launch.py`, `hardware_pick_driver.py`; separate from packing strategy | [Planning ownership](../src/luggage_planning/README.md) |
| Orin perception and recording | D555 pickup, LiDAR occupancy and local capture have separate responsibilities | [Data contracts](architecture/pickup_recording.md), [available branches and acceptance](status/perception_recording_20261212.md) |
| Read-only planning diagnostics | `planning_diagnostics.launch.py`; no controller/vacuum authority | [Planning ownership](../src/luggage_planning/README.md) |
| Map evidence | one selected O/`observer` or G/`grid_g` owner; shared read-only snapshot boundary | [Map boundary and comparison semantics](../src/luggage_mapping/README.md), [cargo grid](architecture/cargo_grid.md), [observer](../src/uld_occ_observer/README.md) |
| Device/TCP deployment | `deployment_ws`; site-specific ROS2 trajectory executor | [Deployment guide](../deployment_ws/README.md), [hardware references](hardware/README.md) |
| Frozen segmented compatibility | explicit `planning_pipeline=legacy_segments`; not the default packing route | [Route selection](../src/luggage_planning/README.md#selecting-the-route) |
| Research / evaluation | separately configured tools; their results do not authorize production motion | [Research](research/), [validation contract](architecture/validation.md) |

## Configuration and coordinates

For the simulation launch, CLI settings override the grouped profile, which
overrides built-in fallbacks. The default `profile_config` is
`joint_operation.profile.yaml`; its effective route is `joint_operation` even
though the built-in no-profile fallback is `legacy_segments`. The complete
composition records resolved settings in `launch.json` under its run directory.
`frame_runtime` is a separate legacy compatibility setting, not a route selector.
G is an explicit alternative; selecting it does not establish physical qualification.

The default profile's operating values, and the launch arguments that pass them
through, are:

| Setting | Value | Role |
|---|---|---|
| `operation_o_sources` | `lidar` | Occupancy input. Pickup detection still uses RGB-D. |
| `collision_margin_m`, `vertical_collision_margin_m` | `0` | Occupied cells keep their measured size. |
| `planar_padding_m` | `0.01` | Safety envelope: 1 cm on each local X/Y face of the measured box. Height is not padded. |
| `operation_payload_mask_padding_m` | `0.040` | Extra shell, every face, outside that envelope while a box is carried. Robot self-mask padding is not added again. |
| collision penetration | `0.001` m | Shared geometric contact tolerance. See [collision policy](architecture/collision_policy.md). |
| `max_step_size` | `0.01` s | Simulation physics step in `worlds/airport_loading.sdf`. |

A custom profile that omits `operation_o_sources` still hits the launch builtin
`rgbd_lidar`. Hardware joint-operation packing uses LiDAR occupancy unless the
caller passes another `map_sources` value.

The default scene is
[scene_tf_deploy_update.yaml](../src/luggage_description/config/scene_tf_deploy_update.yaml).
Use the active configured scene for transforms and geometry. Container absolute
floor/ceiling coordinates and usable height are different: in this deployment
they are 0.53 m, 2.01 m and 1.48 m respectively. World/base do not coincide.
Use `container_usable_dimensions` for sizes and the named floor/ceiling getters
for coordinates; see [frame contracts](architecture/frame_contracts.md) and
[container geometry](architecture/container_geometry.md).

## Build and verification

Follow the [production build/run guide](../scripts/production/README.md).
`scripts/production/run.sh COMMAND [ARGS...]` selects the production install
without inherited workspace overlays. Inspect its build receipt and install
check before attributing a run to edited source. Offline/import/install checks
do not replace a complete-operation run; simulation success does not establish
real-cell geometry or sensor qualification. Read dated reports as evidence for
their named revision, profile and workload.

## Documentation map

- `architecture/`: normative structure and data-pipeline rules; changes that
  contradict them are defects. Start at [architecture/README.md](architecture/README.md).
- `plans/`: active implementation and discussion plans. Index:
  [plans/README.md](plans/README.md).
- `research/`: bounded research notes (not production contracts).
- `hardware/`: current device references. Historical dual-machine YOLO notes
  are under `archive/hardware/`.
- `status/`: current validation records and evidence pointers.
- `agents/`: per-role session notes and the cross-CLI mailbox
  (`agents/discuss/OPEN.md`). See [agents/README.md](agents/README.md).
- `archive/`: completed or retired plans, status gate reports, and outdated
  context. Do not treat as current route.
- [CONTEXT.md](CONTEXT.md): short current-route orientation.
