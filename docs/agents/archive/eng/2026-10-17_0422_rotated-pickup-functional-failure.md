# 2026-10-17 -- Rotated pickup exposes prior and verification failures

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn made progress via exact candidate audit and timing repair. This turn froze and ran one unscored two-box simulation at clean 2f16b6dd, first pickup yaw 1.5708, second yaw 0, with occupied scene retained. First case adopted prior and completed 8/8 legs, verified OCC and HOME, XY error 0.946 mm. Second measured prior returned NO_VALID_GRASP after 32 stage-zero collision refusals across eight slots/four grasps (mainly payload vs OCC voxels). Fallback obtained a certified route and executed 8/8 legs, but final verification failed PLACE_VERIFY_XY at 47.303 mm. Rehearsal failed, driver/harness exit 1, approximately 696 seconds. Session is terminal and domains 7/8 empty.

Exact Select goal composed to world differs from captured release pose in XY by only 0.0138 mm. This separates release target transport from the later reported mismatch; it does not establish physical post-release displacement because aborted verification omitted raw settled poses. Per-trial replay also flags missing last_boundary. Preserve failure as incomplete verification-replay evidence, not success. Full prior/typed CDR and scene/bag artifacts are durable. Commit e6e1affa saves raw expected/observed verification poses before commit/verification abort; syntax/diff checks and luggage_gazebo build pass. No live verification of this instrumentation yet, no rerun spent. Goal remains active and full original F1/F2/F3/performance acceptance incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_two_box_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/rotated_two_box_cycle01/failure_summary.json`
- `docs/status/evidence/placement_prior/g1/rotated_two_box_cycle01/prior_boundaries/0307.cdr`
- `docs/status/evidence/placement_prior/g1/rotated_two_box_fixture01/build_capture.log`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/scripts/place_smoke_driver.py`
