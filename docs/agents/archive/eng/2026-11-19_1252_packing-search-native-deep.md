# 2026-11-19 -- Archived S20 deep native validation

- role: eng
- agent: codex-frontier
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: NATIVE-DEEP
- base_revision: 2e45cc64befcf5933da7c0fec11ac1d262b8d11f
- started_at: 2026-11-19T12:33:05+08:00
- completed_at: 2026-11-19T12:52:00+08:00

## Summary

Actual archived measured S20 geometry reaches a deep region-0 target through
native local paths, connections, time parameterization and full six-leg
certification. First boundary fails native container contact; paired old interior
candidate succeeds. This validates the standalone branch, not live packing.

## Requirement

Validate at least one new deep target from actual GEN8 S20 measured inputs using
native full-chain certification before live scoring; no Gazebo or runtime edits.

## Changed

Evidence-only runner `O3/native_deep/replay.py`, audit and preserved attempts.
No production files, tests or root-owned scripts modified. Existing tested code
revision is `d8f60324d7a7f03f431f64711a574e5ca7583183`; manifest records unrelated
shared dirty state. Diagnostic evidence is in the repository's ignored evidence
tree rather than added to the production artifact.

## Verification

- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/replay.py --output docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/attempt05`: PLAN_READY in 22.465591 s, manifest passed=true, native all_valid=true; 2 local, 11 connection, 53 IK and 1 certification calls.
- `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/audit.py`: passed; serialized plan identity/geometry, six legs, three exact phase payloads/ACM, native records and static object hashes verified.
- Target `[.515,-.095,.6387333900993989]` vs original `[.005,-.005,.6387333900993989]`; exact actual attachment digest `d79d80e6462b825b9592792f50e267e20c9d28fe4b98bd184d1be974951beaf7`.
- First boundary actual native contact penetration 2.42068e-05 m against container during place entry; diagnostic preserved, existing paired interior continuation repairs opportunity.
- Baseline archived full unloaded pick scene is rebuilt through existing scene owner; newly reconstructed snapshot uses a new identity. Existing admission and full native gates unchanged.
- All domain176 native processes exited 0, worker stopped; no sim.
- Failures attempts01--04 preserved, including final serialization failure after native plan success in attempt04. Full historical preparation RPC replay and live reliability: not_evaluated.

## Result

Pass at `d8f60324d7a7f03f431f64711a574e5ca7583183` for the assigned archived native
branch gate. No new runtime code commit was needed.

## Pointers

- `docs/agents/discuss/2026-11-19_1232_packing-search-native-deep.md`
- `docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/README.md`
- `docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/attempt05/manifest.json`
- `docs/status/evidence/packing_search_optimization/20261119/O3/native_deep/attempt05/audit.json`
