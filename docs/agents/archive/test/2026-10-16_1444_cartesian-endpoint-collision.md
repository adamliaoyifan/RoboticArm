# 2026-10-16 -- Cartesian endpoint collision cause

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Native offline replay of the saved req-1a/edge-0000 reproduces fraction
0.9833333333333333 and exactly the saved final joint state. Next-step IK exists
but mid360_mount_frame collides with airport_container_real. The requested
endpoint also has bounded IK with the same collision. No callback and a
single-pair ACM exemption independently give fraction 1; these are private
in-memory diagnostic controls only. Both sensor and TCP have fixed ancestry to
elfin_link6, so changing the approach or IK branch while preserving the complete
TCP target cannot remove the target's rigid-body collision.

No product code, live ACM, safety gates, Select acquisition or simulation changed.
An unrelated sim was left untouched. Installed native MoveIt 2.5.9 and clean
223d3a7 runtime load the exact saved model/request/scene; evidence harness has
zero service calls. Eleven missing-interval probes and hashes are preserved.
This supports cheap full-tool target collision filtering before arm searches;
no pick-offset success, end-to-end speedup or formal corridor acceptance claimed.
The separate J3 acceleration failure and six-fixture gap remain unresolved.

## Pointers

- docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_endpoint/README.md
- docs/status/evidence/bounded_cartesian/g1/diagnosis_20261016_endpoint/result.json
- docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md
