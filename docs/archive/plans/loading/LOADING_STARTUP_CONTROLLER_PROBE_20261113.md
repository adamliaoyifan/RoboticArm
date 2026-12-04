# Correct controller-manager startup readiness

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: STARTUP-RPC
- base_revision: eec3d3e91d8db1fb7e1e84f0d77322adb998e50a

## Evidence and scope

Regression04 never reached a product unit. RSP reports a failed get_parameters
response; plugin receives no URDF, controller manager does not construct, sensor/
joint readiness expires. Underlying RMW transport cause is not isolated.
The watchdog announces ready at0s because global graph names also include
clients: controller_client_only_01.json reproduces phantom readiness in domain178.
Repair watchdog behavior, not perception/planning or the vendor plugin. Preserve
that transport failure and do not claim it solved by watchdog qualification.

## Acceptance

Use actual generated ListControllers in a dedicated rclpy context/domain178:
1. Only a client, no server: graph contains service name, probe must return false
   within supplied short bound. Original graph-only predicate would pass.
2. Real responding server: probe must wait and require actual response, capture
   original response, return success even with empty controllers (active-controller
   qualification stays the driver's separate gate).
3. Service advertised but executor deliberately does not answer: false within
   global bound, reason distinguishes unresponsive from not discovered.
AND over three deterministic conformance cases; no startup reliability rate.
Existing startup_probe regressions pass; skips reported separately.
No Gazebo needed for offline gates. Record command/context/input/response and
elapsed wall time; retain all failed fixtures under evidence root, <=64MiB/case.
Script accepts existing timeout flag and preserves launch success/failed markers.
One persistent typed client, one request within existing total timeout; no
per-poll node construction, hidden retries or generic millimetre thresholds.

## Integration

Add optional startup evidence path via runner environment. Archive original
request/response and result even if manager is absent. Controller-manager probe
success does not establish controller active or sensors ready. Build/check
installed source and run one fresh owned readiness-only rehearsal (unscored).
If successful, current frozen O floor/floor/stack regression follows. Preserve
readiness failures and never count pre-first-box failure as a product unit.
Any new transport failure receives a named gate result; do not blindly retry.
Use existing production runner and teardown; no parallel worlds.

## Commands and revision rule

production/run.sh python3 production/test_source.py -q on new
src/luggage_gazebo/test/test_controller_manager_probe_native.py and existing
src/luggage_gazebo/test/test_startup_probe.py. Test env sets source evidence path
LOADING_STARTUP_TEST_EVIDENCE and isolated ROS context178; original generated
CDR/metadata required. Capture source hashes/dirty bytes and exact command before
run; zero source drift, all context shutdowns required. Source/tests/doc only
owned commits; local plans/status ignored. Full sensor failure root cause and
physical/hardware qualification remain separate pending work.
