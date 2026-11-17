# 2026-10-20 -- Prepare lossless production-transit diagnostic capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Committed offline preparation at c240a796 on agent/eng/integration-prior-g1,
from 550862ca. Corrected the preceding audit: the old 2c log omitted
accelerations; it does not establish whether the historical submitted array
was empty or populated and is not evidence that trajectory fields were wrong.
Explicit empty arrays are valid original semantics and remain empty through
the existing typed admission and executor submission code.

Added a focused node-layer recorder that persists complete CDR, full decoded
fields, hashes, headers, exact sec/nanosec, action UUIDs, correlation and separate
local receive clocks. Writes are atomic, bounded and non-overwriting; errors
are sticky. Added an offline self-check CLI and actual ROS-message tests.
No production callbacks were wired, no ROS nodes created, no simulations run,
and no planning, speed, waits or safety gates changed.

The revised next diagnostic captures a new same-run certification/executor/FJT
chain, stops after the first transit plus 60-second hold through normal control
flow, retains every result and never automatically reruns. The plan explicitly
remains not dispatch ready: actual FJT receive capture, high-rate stream
recording/health and bounded normal-exit behavior remain unimplemented and
unverified. Historical replay remains unadmitted; old logs are not guessed.

## Verification

Source /opt/ros/humble/setup.bash, primary install/setup.bash and satellite
install/setup.bash, then from the satellite root:

`PYTHONPATH="$PWD/src/luggage_planning:$PYTHONPATH" /usr/bin/python3 -m pytest -q --tb=short src/luggage_planning/test/test_ros_boundary_capture.py`

12 passed. Covers empty/zero/populated accelerations, actual typed submit
conversion, certification/action requests, source stamps/status, NaN effort,
UUID conflict, budget exhaustion, corruption and concurrent writes. Initial
UUID validation rejected numpy uint8; fixed and preserved diagnostic summary.

`PYTHONPATH="$PWD/src/luggage_planning:$PYTHONPATH" /usr/bin/python3 scripts/g3/verify_trajectory_capture.py docs/status/evidence/occ_owner_b1/gate3_aprime/production_capture_prep_20261020/selfcheck_final`

15 synthetic offline messages persisted and recovered exactly. No ROS graph or
robot motion. Local synchronous write median 4.36ms, max 51.41ms; does not
establish live callback overhead and must not be attached synchronously to
high-rate feedback callbacks. `git diff --cached --check`: pass before commit.

## Pointers

- Commit: c240a796.
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/ros_boundary_capture.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/test/test_ros_boundary_capture.py
- /tmp/elfin-master-pack-baseline-g3/scripts/g3/verify_trajectory_capture.py
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/production_capture_prep_20261020/PLAN.md
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/production_capture_prep_20261020/manifest.json
- docs/agents/eng/2026-10-20_2c-replay-input-audit.md
