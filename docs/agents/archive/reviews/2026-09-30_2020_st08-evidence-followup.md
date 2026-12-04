# 2026-09-30 -- ST08 evidence follow-up

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Inspected evidence-only commit `1795a69` on `integration/frame-migration-st08-20260930`. The matched packing comparison and missing evidence availability findings in the earlier progress check are resolved. This is an evidence check, not full implementation acceptance or ST09 dispatch.

Directly compared collected node IDs: base `8debda0` and candidate `0dadfe0` each have the same 128 packing IDs. Both logs record 1 failed, 127 passed, 81 subtests; the failure is `test_matching_geometry_answers_with_its_hull_hash`, with `ATLAS_IDENTITY_UNVERIFIED: urdf hash missing`. Environment listings use the shared ST08 install and the corresponding checkout source modules; the manifest records ROS_DOMAIN_ID=87. The original collection failure remains an unsuccessful attempt and is not the comparison evidence.

Planning collections contain all 678 base IDs and exactly 12 additional candidate IDs, all in `test_frame_migration_execution.py`. Logs report 678 and 690 passed respectively, each with 171 subtests. Parsed 192 execution JSONL records. Reloaded the negative bundle and verified the empty request_id, expected/actual MISSING_IDENTITY code, and execute/scene/attach counters of zero; the saved reload check agrees. All manifest-listed files exist and match recorded byte sizes. No product tests were rerun.

The earlier statement that the packing failure was not established as pre-existing is superseded by this matched comparison. The earlier statement that logs, environment listings, collected IDs and negative capture were absent is superseded by the committed run directory. This check does not certify every acceptance-matrix requirement, live ROS behavior or hardware motion, and changes no task lifecycle state.

## Pointers

- `docs/agents/reviews/2026-09-30_2003_st08-progress-check.md`
- `docs/agents/discuss/2026-09-29_1705_frame-stage-08.md`
- `/tmp/elfin-frame-migration-st08/docs/status/evidence/frame_migration/ST08-20260930/run/manifest.json`
- `/tmp/elfin-frame-migration-st08/docs/status/evidence/frame_migration/ST08-20260930/run/comparison.json`
- `/tmp/elfin-frame-migration-st08/docs/status/evidence/frame_migration/ST08-20260930/run/negative/bundle.json`
