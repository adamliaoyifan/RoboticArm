# 2026-10-17 -- Frozen manifest functional replay entry

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn produced regression evidence and a failure-path fix. Commit dede7125 adds the missing functional_replay.py --manifest/--output entry point for captured-consumer native plan-only replay. It verifies a clean pinned revision, explicit inputs and implicit ledger-selected request/stats, model identity and candidate files before launch. Seven behavioral tests cover changed explicit/implicit inputs, missing hashes and unsupported deployment claims. Without --run it validates only; with --run it delegates to the existing isolated bounded replay and retains its artifacts and teardown. The supported mode is explicitly not F1 recovery or actual deployment F2. No acceptance thresholds changed.

Created a twelve-file hash manifest from the repaired dense second-box capture and ran it through the new entry at clean dede7125. Native replay passes, exact consumer request preserved, eight edges certified, elapsed 4.141904651 seconds, certification wall 1.178 seconds. Wrapper exit zero, callback shutdown complete, dedicated domains empty. No Gazebo or execution. F1/F2 remain not_evaluated, as do formal F3 and performance. The broader goal remains active; the new entry makes the existing captured-consumer verification reproducible, not a replacement for missing deployment/recovery evidence.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/functional_replay.py`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/FUNCTIONAL_REPLAY.md`
- `docs/status/evidence/placement_prior/g1/functional_entry01/tests.log`
- `docs/status/evidence/placement_prior/g1/functional_entry01/manifest.json`
- `docs/status/evidence/placement_prior/g1/functional_entry_native01/result.json`
- `docs/status/evidence/placement_prior/g1/functional_entry_native01/native/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
