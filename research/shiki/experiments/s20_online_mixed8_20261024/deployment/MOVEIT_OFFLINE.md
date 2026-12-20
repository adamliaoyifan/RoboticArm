# Optional MoveIt backend (2026-11-30)

The default remains `--planner-backend custom`. The additional
`--planner-backend moveit` supports stacked14 offline previews and explicit
`run --execute` with the existing native / servoj_replay executor. The default
backend and controller/ServoJ code remain unchanged.

## Implementation

The two backends share nominal box models, centred grasp candidates, supported
right placement, entry-route templates, current scene prefixes, joint policies,
reference conversion and final CAD/geometry checks. MoveIt generates pick
joint/cartesian paths and the complete loaded-place/empty-return paths. It does
not receive old Newton trajectory solutions as goal hints (exact taught joint
waypoints are shared task inputs). MoveIt uses Pilz LIN for straight segments,
Pilz PTP for nonstraight/joint-goal transfers (including the outside flip and
empty return), with an OMPL RRTConnect fallback when PTP rejects. LIN retries smaller Cartesian rate factors
when joint-limit checks reject a faster request; attempts count toward wall time.

ROS runs under system Python in a separate sidecar, with loopback-only isolated
ROS domains. A robot root fixed transform reproduces the current world/base
calibration. URDF includes the planning Mid360 collision housing. Original
self-collision exclusions, pedestal contacts, suction touch links, source-ground
allowances, held attachment and frozen release transitions are represented.
Original FCL and joint/line/flip checks remain authoritative after planning.
FK parity gates setup at 1 mm / 0.1 degree. Unchanged static meshes are not
resent every segment. A rejected scene update invalidates the service session.

The current legacy runtime still loads Newton for common FK/CAD infrastructure;
its startup cost is included. No claim of a pure MoveIt-only runtime or speedup.
Humble move_group destructor failures were observed on graceful shutdown. At
session end only the owned, execution-disabled move_group child is killed and
reaped, avoiding that destructor path. No real controllers are configured.

## Reproduce the same-input comparison

From /home/hku_reconova/pacake_loader/shiki, run these separately:

```bash
./s20-run plan --task-mode stacked14 --planner-backend custom \
  --observation /home/hku_reconova/pacake_loader/shiki/experiments/s20_online_mixed8_20261024/runs/run_20261128_183558_304511/round_1/observation \
  --preview-rounds 2 --rounds 2 --contact-offset-z-m 0.0

./s20-run plan --task-mode stacked14 --planner-backend moveit \
  --observation /home/hku_reconova/pacake_loader/shiki/experiments/s20_online_mixed8_20261024/runs/run_20261128_183558_304511/round_1/observation \
  --preview-rounds 2 --rounds 2 --contact-offset-z-m 0.0
```

This repeats one recorded observation for two nominal arrivals, accumulating
each backend's own predicted scene. Fresh perception and physical movement are
not measured. Compare whole preflight including all failed attempts, bootstrap,
scene updates, original FCL checks and exports; do not compare only MoveIt's
reported last-request planning_time. No automatic custom fallback is performed.

## Initial evidence

Same-recorded-input previews passed both rounds. Custom preflight was
32.79 / 12.53 s; MoveIt was 52.95 / 24.41 s in these single measurements.
Place references contained 1449 / 1073 samples for custom versus 3021 / 2231
for MoveIt, so final validation can outweigh faster planner calls. These are
not statistical performance guarantees. Two *different* recorded observations
also passed with current first-box predicted occupancy carried to the second.
The default custom first-box joint reference remained bitwise unchanged.
Full evidence: records/S20/moveit_implementation_20261130.json (from shiki root).

MoveIt pose goals currently use 1 mm position and 0.005 rad orientation
tolerances; the shared final validation thresholds remain unchanged. Internal
optimizer/IK settings differ across backends, so this compares the current
configurations rather than mathematically identical optimization problems.
ROS domain reservations use process locks to prevent simultaneous offline
sessions sharing a planning scene. Twenty-three regression tests and a
ROS-sidecar configure/FK/clean-stop smoke check passed.

## Optimization evidence (2026-11-30)

MoveIt timing is preserved instead of applying the legacy quintic time warp
a second time. References are only stretched when needed to retain the
existing sampled speed/acceleration limits (pick 12 deg/s and 10 deg/s^2;
place/return 25 deg/s and 50 deg/s^2). Untimed OMPL paths keep legacy retiming.
Timed pick output retains the original <=3 cm sampled body-travel CAD bound,
endpoints and joint reversals; intermediate clock samples are not all promoted
to geometric anchors.

For empty return, a validated lane-exit incumbent is obtained before the direct
alternative. An alternative whose generated reference is already longer than
the incumbent is discarded before expensive CAD checks. Selected references
still undergo all original checks.

TCP geometry checks use batch CPU FK and validate five samples per segment
against native FK (1e-5 m / 1e-5 rad), falling back on mismatch. Geometry
constraints are checked on every reference point. Place/return still use native
FK/FCL on every emitted 20 ms reference point. No collision margin was relaxed.

In one same-recorded-input comparison, preflight changed from 52.95 / 24.41 s
to 41.05 / 12.06 s. Recipe export is separate. Measurements vary and the first
MoveIt round is still slower than the custom reference (32.79 / 12.53 s).
Both optimized offline rounds passed, their complete references satisfied rate
limits, 27 regression tests passed, and custom first-box pick/place references
remained bitwise identical. See records/S20/moveit_optimization_20261130.json.

`plan --observation PATH` loads a recording, performs no camera capture and
sends no motion or IO. The UI now reports completed offline previews instead
of hardware-cycle counts. The initial offline-only guard has now been replaced
by the supervised execution contract described below; offline tests themselves
do not demonstrate physical robot performance.

## Explicit supervised execution

MoveIt only generates trajectories. Motion is dispatched through the existing
`native_cycle_bridge.py` / SDK `StartServo` + `PushServoJ` 20 ms loop, with
unchanged actual-start checks, controller state checks, valve confirmations,
fault stops and occupancy commits. No ROS controller execution is enabled.
`moveit --execute` requires stacked14 and `--execution native
--native-backend servoj_replay`; recorded `--observation` remains nonexecutable.

Both recipe outputs record the planner backend and reject mixed pick/place
backends. Every exported MoveIt stream is additionally checked against its
validated source polyline and original sampled stopped-endpoint rate caps.
The existing place_reference_time_scale=4.0 is retained for both backends.

```bash
cd /home/hku_reconova/pacake_loader/shiki
./s20-run run \
  --task-mode stacked14 --planner-backend moveit \
  --stack14-region both --rounds 2 \
  --contact-offset-z-m 0.0 \
  --execution native --native-backend servoj_replay \
  --vacuum-feedback operator \
  --native-speed-scale 1.0 --place-speed-scale 1.0 --return-speed-scale 1.0 \
  --place-slow-stage HORIZONTAL_INSERT \
  --place-slow-start 0.25 --place-slow-end 0.65 \
  --place-slow-scale 0.4 --place-slow-ramp-s 0.5 \
  --return-slow-stage HORIZONTAL_EMPTY_SHIFT \
  --return-slow-start 0.50 --return-slow-end 0.70 \
  --return-slow-scale 0.5 --return-slow-ramp-s 0.2 \
  --execute
```

This starts the two nominal arrivals with no previous top-box scene state.
Use it only with the corresponding physical starting scene. Fresh capture and
complete preflight run before pick/place; the existing observation return may
move before capture. Operator tokens 1/2/3 are entered on site. Slowdown stage
fractions refer to the newly generated path, not the old trajectory's fault
coordinates; an absent return stage is logged and skipped.

36 regression tests passed. A fresh two-round offline run passed the exported
stream checks. An in-process fake SDK executed both pick/place recipes and
verified rejection of a 0.1-degree start discrepancy and a simulated 20018
fault stop with suction retained. No real SDK was constructed by that smoke
test and no physical MoveIt motion has been tested. Evidence:
records/S20/moveit_execution_comparison_20261130.json.

## Initial source support contact correction

A recorded 2026-11-30 live input failed Pilz LIN at PICK_VERTICAL_CLEARANCE
because the attached source box had 4.576 mm model overlap with the measured
ground. The original native validator permits only measured initial overlap
and rejects deeper penetration; this rule was missing from the MoveIt ACM.
The bridge now validates the start with original FCL and sends measured proof.
Only this initial vertical lift can add the source/ground ACM pair. All final
native CAD checks and the measured depth bound remain unchanged. Invalid
MoveIt plans now report start-state contact names and depths.

40 tests passed, including deeper-penetration rejection. Both recorded-input
previews and fake SDK pick/place execution passed; no real motion was sent.
Local stage speed caps remain in the native executor for either planner.
They follow stage-local source time, not old geometric fault coordinates.
In this replay, HORIZONTAL_EMPTY_SHIFT existed in round 1 but not round 2;
the latter correctly logged the absent return stage and skipped that local cap.
See records/S20/moveit_support_fix_20261130.json.
