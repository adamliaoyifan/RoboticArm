# Capture mixed-input refusal boundaries before diagnosis rerun

Parent LOADING-TOLERANCE-GO-20261113; S5-MIXED-BOUNDARY-CAPTURE generation1.
Base/plan b88ea606661d875431396a69c38ba46b7583f300; depends none (repair prerequisite).
Owner eng/codex/gpt-6. Evidence mixed_boundary_capture under 20261114.

## Measured requirement and scope

Mixed full-model O01 finished three boxes, but its retained final window had
69 unmasked LiDAR and zero masked outputs. Necessary-chain replay shows future
TF arrival as a hypothesis. Actual self-mask and LiDAR preprocessing refusal
statuses are published but not recorded. Add existing /luggage/observation/
self_mask_status to every sensor capture and lidar_status in rgbd_lidar mode.
No sensor, TF, fusion, payload, timing, planning or acceptance policy changes.
Closest production README explains boundary capture and timing uncertainty.

## Finite acceptance

Run the existing source and installed-import runner/launch selection matrix:
scripts/production/test_observation_source_selection.py, test_simulation.py,
test_depth_dropout_diagnostic.py and src/luggage_gazebo/test/test_operation_launch.py,
test_operation_map_selection.py. Both backends, None/rgbd/rgbd_lidar overrides,
invalid refusal and default/mixed detector capture selection are included.
Each named case at least once per environment, zero failure/error/skip; AND over
finite cases, no per-unit reliability or latency inference. Expected 94 units
per environment unless the collected inventory proves otherwise. Test path
includes src/luggage_planning/test for shared fixtures; pre-import installed
luggage_gazebo in installed mode. Save collection and JUnit, do not count failed
collection as passing. No simulator or new network node in added tests; existing
isolated snapshot fixture cleans its ROS participant.

Root script isn't installed: reuse stable package build86 iff all package
source_after hashes still match, and freeze/hash owned root files separately.
Commit only the three owned root code/doc/test files. Source/installed runs must
use identical owned root bytes. Preserve foreign dirty files unchanged.

## Evidence and next integration

Retain command/environment/revision/dirty baseline, source/root hashes, JUnit and
logs under mixed_boundary_capture/, cap 256 MiB. Boundary is topic-selection
input -> actual runner arguments, tested offline; any failure freezes inputs,
outputs and traceback in its attempt directory. No runtime claims from this
matrix. Next separately claimed non-scored startup captures actual node refusal
statuses before changing TF behavior or repeating mixed three-box acceptance.
