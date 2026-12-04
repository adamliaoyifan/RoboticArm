# 2026-10-23 -- XY-only release gate and one n=3 attempt

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User G2 delivered: plana8f14d35, frozen product8afbec19, evidencea9175a71. Kinematic position acceptance uses XY Euclidean distance<=5mm; Z (including>50mm) and3D error remain observations. Exact sampled/declared poses, XYZ delta, command host/sim times added. Existing geometry, freshness and final verification unchanged.68 focused behavioral tests passed with peers loaded; colcon build and installed/source identity passed; unscored startup rehearsal passed.

One frozen n=3 suite:1 attempted/0 packed,2 not_attempted,292.0s,exit1. First box selected direct/slot12,8 certified and8 executed legs,release passed,COMMITTED→VERIFIED→HOME entered. Return-observe call then threw PEER_LEASE_EXPIRED placement_planner (>2s lease), so full-box success and n=3 not achieved. No in-run change or extra suite. No live>50mm Z sample demonstrated; policy relaxation covered offline only.

Exception precedes _dump_place, so fallback evidence omits trial.json, exact in-memory release inputs and driver ring/replay manifest; runtime raw heartbeat sequence also missing. capture_complete/replay_possible=false explicitly recorded. Do not rerun the same gate without fixing exception-path persistence and heartbeat capture. No cause claimed for lease expiry. Raw byte cap and empty contact limitations retained.84files/~161MiB primary-copy hashes verified; bigbin locally preserved and hashed rather than committed. Owned sim/bridges stopped.

## Verification

- ROS/install overlays sourced, source package prepended: `python3 -m pytest -q src/luggage_gazebo/test/test_kinematic_release.py src/luggage_gazebo/test/test_release_pose_stream.py src/luggage_gazebo/test/test_pose_text.py src/luggage_gazebo/test/test_release_capture.py src/luggage_gazebo/test/test_payload_attachment_gate.py src/luggage_gazebo/test/test_release_failure_contract_driver.py`:68passed.
- `colcon build --packages-select luggage_gazebo --event-handlers console_direct+`:pass; installed driver SHA identical.
- `PHASE2_STARTUP_ONLY=1 PHASE2_RUN_OUT=<evidence>/rehearsal_01 bash scripts/g3/n3_functional_run.sh`:pass.
- `PHASE2_RUN_OUT=<evidence>/live_01 ELFIN_RELEASE_CAPTURE_DIR=<evidence>/live_01/release_capture bash scripts/g3/n3_functional_run.sh`:exit1,one n=3 attempt blocked by runtime readiness lease.

## Pointers

- `docs/agents/discuss/2026-10-23_1106_release-format-g2-xy.md`
- `/tmp/elfin-master-pack-baseline-g3/docs/plans/RELEASE_XY_ONLY_20261023.md`
- `docs/status/evidence/occ_owner_b1/release_xy_only_20261023/REPORT.md`
- `docs/status/evidence/occ_owner_b1/release_xy_only_20261023/live_01/metrics.json`
- `docs/status/evidence/occ_owner_b1/release_xy_only_20261023/live_01/exception_boundary.json`
