# 2026-09-17 Deployment and HW Checklist

## Scope

This checklist is for supervised real-cell commissioning only. It does not
approve unattended operation, production multi-box loading, real placement, or
autonomous carrying-fault recovery.

## Current blockers

- Gate 5 sealed pick is not accepted.
- Real trajectory executor H0--H5 qualification is incomplete.
- Waypoint backend stop-start continuity is unresolved; production target is
  zero internal zero-speed gaps of 80 ms or more.
- Production ROS 2 orchestrator is not integrated on current master.
- Hardware pick driver is commissioning tooling, not production recovery logic.
- Real placement and persistent multi-box cycle are not qualified.

## Before any powered test

- One trained operator remains at the e-stop.
- No payload and no bag under the tool for H0--H3.
- Swept volume is clear.
- Pendant speed override and safety configuration are recorded.
- Exactly one CPS motion owner is running.
- Exactly one `/joint_states` real-hardware publisher is running.
- Old `record_site`, trajectory executor, Noetic executor, pendant program,
  and duplicate hardware-pick processes are stopped.
- Vacuum outputs are off: `DO0=0`, `DO1=0`.
- Evidence directory and bag name are timestamped.
- Failed runs are preserved before any rerun.

## Revision gate

```bash
cd ~/work/elfin_humble_ws
git rev-parse HEAD
git status --short
```

Do not test an unidentified dirty tree. Record any dirty file that affects:

- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/huayan_interface.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/trajectory_executor_node.py`
- `deployment_ws/src/elfin_trajectory_executor/config/executor.yaml`
- `deployment_ws/src/elfin_trajectory_executor/launch/`

## Build and offline tests

```bash
cd ~/work/elfin_humble_ws/deployment_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select elfin_trajectory_executor --symlink-install
source install/local_setup.bash

cd ~/work/elfin_humble_ws
source /opt/ros/jazzy/setup.bash
PYTHONPATH=deployment_ws/src/elfin_trajectory_executor:${PYTHONPATH} \
  python3 -m pytest -q deployment_ws/src/elfin_trajectory_executor/test
```

Pass criterion: collection succeeds and every test passes. Any skip must be
named and justified in the evidence summary.

## H0 -- read-only controller qualification

- Start patched executor without sending a trajectory.
- Record CPS SDK, CPS controller, Codesys, and robot versions.
- Record all six values from `HRIF_ReadJointMaxVel`.
- Record all six values from `HRIF_ReadJointMaxAcc`.
- Record all six values from `HRIF_ReadJointMaxJerk`.
- Confirm the log contains controller velocity, acceleration, and jerk limits.
- Confirm no `HRIF_SetJointMax*` API is called.

Pass criteria:

- Six finite positive velocity values.
- Six finite positive acceleration values.
- Effective velocity and acceleration are no greater than 80 percent of the
  returned controller minima.
- Effective velocity remains at least 1 deg/s below effective acceleration.

If velocity or acceleration limits are unavailable, stop. The executor must
remain not ready and reject hardware goals.

## H1 -- invalid profile rejection with zero motion

Start with invalid acceleration:

```bash
ros2 launch elfin_trajectory_executor jazzy_real.launch.py \
  max_velocity_deg:=20 command_acceleration_deg:=0.5
```

Send a small collision-free two-point joint trajectory.

Pass criteria:

- FollowJointTrajectory result is `INVALID_GOAL`.
- Log contains `Trajectory profile preflight failed before motion`.
- Zero `HRIF_WayPoint` calls occur for the goal.
- Maximum measured joint displacement from pre-goal pose is at most 0.05 deg on
  every joint.

Restore `command_acceleration_deg=60` before continuing.

## H2 -- conservative empty-space motion

Use:

- `max_velocity_deg=20`
- `command_acceleration_deg=60`

Run:

- Small single-joint-safe target, 3 times.
- Real `pre_grasp` trajectory, 3 times, clear swept volume.
- `approach`, 3 times, above clearance fixture.
- `attach`, 3 times, endpoint raised to prevent contact.
- One cancellation during slow empty-space motion.

Pass criteria:

- 12/12 segment executions succeed.
- Cancellation case is `CANCELED`.
- Zero CPS 40083 and zero other CPS errors.
- No reverse joint jump greater than 0.5 deg between adjacent 100 Hz samples
  unless present in the desired trajectory.
- Final per-joint error is at most 0.5 deg after settling.
- Final FK TCP translation error is at most 5 mm.
- No `/joint_states` hole greater than 100 ms during motion.

## H3 -- dry Gate 5 profile and stop-start measurement

Start a fresh real-mode recording so the patched executor is the only CPS
owner:

```bash
cd ~/work/elfin_humble_ws/deployment_ws
./scripts/record_site.sh real -o ~/robotarm_bags \
  -n accel60_dry_$(date +%Y%m%d_%H%M%S)
```

In another terminal with the same `ROS_DOMAIN_ID=7`, launch hardware pick with
executor, D555, and scene owners disabled if `record_site` owns them. Keep
attach endpoint above the fixture.

```bash
ros2 run luggage_planning hardware_pick_driver.py --skip-observe
```

Run 10 dry `pre_grasp -> approach -> attach` cycles.

40083-fix pass criteria:

- 10/10 cycles and 30/30 phases succeed.
- Every waypoint uses acceleration and velocity at or below 80 percent of the
  reported controller minima.
- Acceleration is at or below 60 deg/s^2.
- Velocity is at least 1 deg/s below acceleration.
- Zero CPS 40083.
- Zero partial-goal abort.
- Zero uncommanded motion.
- Attach endpoint FK translation error is at most 5 mm.

Continuity measurement:

- Derive joint velocity from positions.
- Segment motion with a 2 deg/s deadband.
- Record count, median, P95, and max internal zero-speed gaps.
- If any internal zero-speed gap is 80 ms or more, H4 buffered backend work is
  mandatory before production readiness.

## Optional S0--S3 ServoJ qualification

Production default remains `execution_backend:=waypoint`.

Only test `execution_backend:=servo_j` after H0--H3 are safe:

- S0: `StartServo` only, no motion.
- S1: push current joints for 1--2 s.
- S2: small empty-space motion with no waypoint-style 0.16--0.20 s stops.
- S3: cancel mid-motion and verify `GrpStop` and recovery.

Do not use `servo_j` for live pickup by default.

## Sealed Gate 5 attempt

Attempt only after H0--H3 pass.

Pass criteria:

- `pre_grasp` succeeds.
- `approach` succeeds.
- `attach` succeeds.
- DI0 seal is detected.
- `pick_retreat` succeeds.
- Box remains sealed and lifted.
- Vacuum contact surface remains flat with no height discontinuities.

## Dynamic Suction A5 static recording

This is static D555 recording only. The robot must not move.

- Pickup observe pose reached and settled.
- D555, scene TF, Livox, and CPS owners are unique.
- Three box sizes measured.
- Platform top Z measured.
- Five platform positions marked.
- 45 cases recorded: 3 sizes x 5 positions x 3 yaw.
- One bag per case or a continuous bag with exact case start/end table.
- GT CSV completed without feeding GT into online or replay inputs.
- Failed cases preserve replay evidence before rerun.
