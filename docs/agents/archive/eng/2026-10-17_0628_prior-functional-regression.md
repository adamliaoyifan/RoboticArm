# 2026-10-17 -- Prior functional chain regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn made product and native validation progress. Ran 30 focused prior/pick/attachment/hardware-consumer/vacuum/selector and simulation-driver test files: 334 passed, 79 subtests passed, two failures. Both initially exposed an outdated borrowed-method test fixture lacking the real optional release-capture hooks. Bound those actual production methods and disabled inherited capture launch configuration only in the offline fixture. Expanded to 33 files including typed candidate pick/build/service capture. This exposed a product failure: admission refusal returns no execution record, but diagnostic event construction called rec.get and hid VACUUM_DETACH behind AttributeError. Commit 1e5fff21 handles absent records, preserving named refusal and zero subsequent return/settle work. Final result: 346 passed, 79 subtests passed; luggage_gazebo build passed. Original and intermediate failure logs retained.

No native runtime or simulation was started this turn. This is focused component-chain coverage, not full F0 acceptance: historical frame-proof inventory mismatches and whole-tool/native gates are not certified by this selection. F1 original same-target recovery, actual-deployment F2, formal F3 and paired efficiency evaluation remain incomplete. No goal completion or speedup claim.

## Pointers

- `docs/status/evidence/placement_prior/g1/functional_regression_current01/manifest.json`
- `docs/status/evidence/placement_prior/g1/functional_regression_current01/expanded_command.json`
- `docs/status/evidence/placement_prior/g1/functional_regression_current01/tests.log`
- `docs/status/evidence/placement_prior/g1/functional_regression_current01/expanded_tests.log`
- `docs/status/evidence/placement_prior/g1/functional_regression_current01/repaired_tests.log`
- `docs/status/evidence/placement_prior/g1/functional_regression_current01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
