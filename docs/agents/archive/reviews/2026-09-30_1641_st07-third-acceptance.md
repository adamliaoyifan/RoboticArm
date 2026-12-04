# 2026-09-30 -- ST07 third acceptance

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

`f4644ace6a1de2216e13438c8c3d43cee2f69d13`: prior product-boundary findings are repaired, but acceptance remains changes-required because the mandatory v1 compatibility test fails. No v1 decoded-field regression was observed. ST08 remains undispatched.

## Findings

**P2 — v1 CDR byte-equality gate remains unstable/failing.** `src/luggage_planning/test/test_frame_migration_selector.py:725` fails in the full battery and in one subsequent instrumented isolated run. That run preserves both complete responses as CDR and decoded JSON: lengths are both 2861 bytes; every decoded field is equal, including carry_segments, rows_json and dump_path. Nevertheless 20 byte offsets differ (see v1-comparison.json). The initial battery also reports differing bytes. This supports a serialization/padding issue rather than an observed response-content regression; exact padding attribution is not yet independently established.

The new test does invoke real callbacks with a fixed request, closing the prior mock/golden-winner coverage finding. Resolve the byte-comparison definition explicitly: compare all typed fields and canonical serialization that excludes or deterministically initializes padding, while preserving exact string contents and sequence order. If this changes the literal plan requirement of identical response bytes, record that acceptance clarification rather than silently weakening the gate. Do not normalize away actual field differences. Retain baseline/current captures and rerun the focused test plus planning battery after the correction.

## Verification

- Exact clean ST07 worktree at f4644ac; no product edits. Existing worktree install reused, not a fresh build. No simulation/hardware motion.
- Previous seven-case replay: control succeeds with d2af5c264f917eef; stale map/hash, invalid grid, v1 grasp, missing stamp and truncated state return expected structured codes.
- Additional six cases: wrong transform source and NaN translation reject with zero select_place_v2 calls; invalid phase and NaN height reject; build v1 grasp and missing stamp reject. Focused suite spies also prove zero build_place_legs_v2 calls for invalid phase and NaN height.
- Full command: `python3 -m pytest src/luggage_planning/test src/luggage_description/test/test_frame_contracts.py -q`, with /opt/ros/humble and worktree install sourced, explicit planning/description source PYTHONPATH, ROS_DOMAIN_ID=87, ROS_LOG_DIR=/tmp/st07-final-audit-ros-log. Result: 1 failed, 692 passed, 228 subtests passed. Sole failure is v1 byte equality; do not report planning 678 passed from this audit.
- Migration checker baseline 50/50; exit 2; expected nine pending F01,F15-F18,F21-F24; proof hashes accepted.
- After preserving the first failure log, instrumented isolated V1Bytes once to capture complete parent-process serialization inputs/outputs. Again failed; complete decoded fields equal. Original failure bytes were not captured by the product test; the diagnostic run supplies durable exact boundary artifacts.

## Pointers

- `docs/agents/discuss/2026-09-30_1159_frame-stage-07-g2.md`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/tests.log`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/reproduction.json`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/additional_boundaries.json`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/capture_v1.py`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/v1-comparison.json`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/v1-0.cdr`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/v1-1.cdr`
- `docs/status/evidence/frame_migration/ST07-final-audit-20260930/checker/summary.json`
