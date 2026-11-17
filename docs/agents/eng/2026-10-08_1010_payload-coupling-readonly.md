# 2026-10-08 -- Read-only check: how the carried box couples to the arm in sim

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Follows the review `docs/agents/reviews/2026-10-08_0955_st09-payload-causality-review.md`.
No sim, no code or config change. Sources read: repo files in
`/tmp/elfin-st09-converge-i`; upstream `gz_ros2_control` tag 0.7.20 and
`gz-physics` branch `ign-physics5` (fetched from GitHub; the installed packages
are `ros-humble-gz-ros2-control` 0.7.20 and `libignition-physics5` 5.4.0, but
the binaries were not byte-compared with those sources).

## 1. How the box is attached

- **Three layers:** (a) MoveIt PlanningScene attach (`SimVacuumBackend.attach`
  -> `attach_pickup_box`, touch link `suction_contact_frame`); (b) gz box pose
  set by `vacuum_controller_node` through `/world/<w>/set_pose` at 30 Hz
  (`follow_step`, `follow_rate_hz=30`); (c) **no physical joint, no external
  force or wrench**. `vacuum_backend.py` docstring: "kinematic follow".
- **The carried box is a static model.** `pickup_visual_sdf(..., static=True)`
  is the default and the spawner uses it; the SDF writes `<static>true</static>`.
  Code comment: carry stays static "so set_pose follow does not fight the
  solver". The driver replaces it with `static=False` only at release
  (`_release_as_dynamic`, run result `dynamic_body: dynamic`).
- **Consequence (source-established):** while carried, the SDF mass (carry-on
  8 kg, inertia from `cuboid_inertia`) and gravity act on nothing. The arm bears
  no payload weight in these runs; the sim cannot show a weight effect. The
  actual run's box mass was not logged (catalog value is passed to the spawner).
- **Possible mechanical coupling is contact only.** The box has a collision mesh
  (friction mu 0.6) and no collision filtering. The spawned robot URDF keeps
  collisions on `suction_panel` (5), `eef_mount_adapter`, `mid360_mount_frame`,
  `camera_link` and the arm links (read from `/tmp/elfin_s20_gazebo.urdf`,
  written 09:46 by a later launch with the same generator, not the capture02
  copy). `gazebo_urdf_utils.gazebo_urdf_from_robot_description` documents
  stripping suction-panel collision for Gazebo, but its only caller is a test;
  the launch path (`_robot_create_node`) does not call it. So a static box can
  contact the panel and the arm can be blocked by it (a static body cannot be
  pushed). Vacuum node comment: attach "often sits ~1 cm into the cube"; driver
  comment: follow lags 6-12 cm. Whether any contact occurred is **not measured**:
  the bag has no box pose during carry (only release GT) and `/tf` holds only the
  six arm joints.

## 2. Payload configuration actually running

Carry: static, mass irrelevant, gravity irrelevant, collision mesh active,
pose teleported at 30 Hz. Release: respawned dynamic with the catalog mass and
`cuboid_inertia`. MoveIt side: attached box with perception-measured size.
The robot links 1-6, `end_link`, panel, adapter, mid360, camera have
`gravity=false` in the spawned URDF.

## 3. Execution interface (source-established unless marked)

- `gz_system.cpp` 0.7.20 `write()`: `target_vel = -gain * (pos - cmd) *
  update_rate`, written as `JointVelocityCmd`. So effective K = gain x
  update_rate = 0.1 x 100 = 10/s (matches the fitted 9.9/s). No clamp in this
  function.
- **Why the log says 0.1 although the YAML says 0.8:** `gz_ros2_control_plugin.cpp`
  creates the `gz_ros2_control` node (line 357) **before** it copies the
  `--params-file` arguments into the rcl context's global arguments (line ~396);
  `initSim` then declares `position_proportional_gain` on that node with default
  0.1. The YAML parameters reach the controller_manager (created afterwards) but
  not this node. The launch log (`set to: 0.1`) and the fitted K agree with this.
- **Limits below the plugin:** `ign-physics5` dartsim `SetJointVelocityCommand`
  sets the joint to the DART `SERVO` actuator; DART bounds a servo joint's force
  by the joint's force limits (the URDF effort 200 N m for joint2 if the
  URDF->SDF conversion carried it into the physics joint; **not verified**).
  Joint friction 40 and damping 40 from the URDF may also enter. So a torque
  limit is possible at the engine level; whether it caused the plateau is not
  established, and no effort data exists.

## What this changes

- "Loaded vs unloaded" in this sim is **not a weight experiment**. It tests
  collision/contact, follow lag and attach logic only.
- The joint2 plateau therefore cannot be a payload-weight effect. Candidates left:
  contact or interpenetration between the static box (or other collisions) and the
  arm, a force/friction bound in the servo constraint, or something pose-specific
  not yet identified. These are not separated by existing data.
- The 0.8 -> 0.1 gain finding is a configuration defect of the sim only; it is not
  a statement about the real servo. Per the review, no calibration to the real
  servo is proposed.

## If a control is needed

Four cells (payload attached/unattached x forward/reverse) on the identical
leg-1 trajectory and timing; plus a contact capture that records box pose and
panel-box contacts, and joint force if the engine can expose it. Three cells
cannot separate payload from direction. Nothing run.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> - **Three layers:** (a) MoveIt PlanningScene attach (`SimVacuumBackend.attach`
>   -> `attach_pickup_box`, touch link `suction_contact_frame`); (b) gz box pose
>   set by `vacuum_controller_node` through `/world/<w>/set_pose` at 30 Hz
>   (`follow_step`, `follow_rate_hz=30`); (c) **no physical joint, no external
>   force or wrench**. `vacuum_backend.py` docstring: "kinematic follow".
> - **The carried box is a static model.** `pickup_visual_sdf(..., static=True)`
>   is the default and the spawner uses it; the SDF writes `<static>true</static>`.
>   Code comment: carry stays static "so set_pose follow does not fight the
>   solver". The driver replaces it with `static=False` only at release
>   (`_release_as_dynamic`, run result `dynamic_body: dynamic`).
> - **Consequence (source-established):** while carried, the SDF mass (carry-on
>   8 kg, inertia from `cuboid_inertia`) and gravity act on nothing. The arm bears
>   no payload weight in these runs; the sim cannot show a weight effect. The
>   actual run's box mass was not logged (catalog value is passed to the spawner).
> - **Possible mechanical coupling is contact only.** The box has a collision mesh
>   (friction mu 0.6) and no collision filtering. The spawned robot URDF keeps
>   collisions on `suction_panel` (5), `eef_mount_adapter`, `mid360_mount_frame`,
>   `camera_link` and the arm links (read from `/tmp/elfin_s20_gazebo.urdf`,
>   written 09:46 by a later launch with the same generator, not the capture02
>   copy). `gazebo_urdf_utils.gazebo_urdf_from_robot_description` documents
>   stripping suction-panel collision for Gazebo, but its only caller is a test;
>   the launch path (`_robot_create_node`) does not call it. So a static box can
>   contact the panel and the arm can be blocked by it (a static body cannot be
>   pushed). Vacuum node comment: attach "often sits ~1 cm into the cube"; driver
>   comment: follow lags 6-12 cm. Whether any contact occurred is **not measured**:
>   the bag has no box pose during carry (only release GT) and `/tf` holds only the
>   six arm joints.

## Pointers

- `docs/agents/reviews/2026-10-08_0955_st09-payload-causality-review.md`
