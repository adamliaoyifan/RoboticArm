# 2026-09-29 -- ST02 shared contract release

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Released ST02 generation 2 at the user's request against ST01's passing
4da9b68047b2fbc2175c11743bf5cd18f62b1fc8. Exact plan 1e01694 pins six v2 message
types, ValidatePoseV2, a reserved endpoint with no server activation, ROS-free
contracts/math/diagnostics and isolated perception/planning message adapters.
Existing v1 types and runtime inventory states remain unchanged. Acceptance is
64 actual ROS serialization cases, named negatives, independent mutation
oracles, a clean build and unchanged baseline checks; no live migration claim.

## Pointers

- `docs/agents/discuss/2026-09-29_1739_frame-stage-02-g2.md`
- `docs/status/evidence/frame_migration/ST02-20260929/plan.md`
- `1e01694`
