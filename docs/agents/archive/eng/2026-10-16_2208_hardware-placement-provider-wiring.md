# 2026-10-16 -- Hardware placement provider wiring

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Committed eb7363a86a9db3b0be38dd20b6b39b71d6e5d292 in /tmp/elfin-placement-prior-g1. Source inspection established that the hardware launch omitted mapper, placement, Select and native certification providers. Added a focused placement-node factory, shared complete peer identity when placement/prior is enabled, dependency rejection, confirmation-required OCC ownership, and native certification with the same URDF/SRDF as MoveIt. Added explicit deployment manifest selection while preserving strict checks. No robot or simulation process launched.

27 focused tests pass (includes older source-text checks, which are not live wiring proof); 12 launch callback/condition behavioral tests pass. Isolated luggage_planning build passes. Exact archived deployment profile passes the strict manifest/atlas gate and resolves the complete provider identity. Current default deployment scene still mismatches its frozen atlas; archived-profile acceptance does not certify the current physical cell. Initial combined test command named a nonexistent test file, collected no tests, and was corrected before the successful run.

F2 remains incomplete: next run the actual hardware plan-only graph with recorded measured inputs and exercise cache hit/miss/stale/retry via the hardware consumer. F1 full recovery, formal F3 six-cycle matrix and performance evaluation remain outstanding. CORE remains claimed; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/hardware_wiring01/tests.xml`
- `docs/status/evidence/placement_prior/g1/hardware_wiring01/resolved_identity.json`
- `docs/status/evidence/placement_prior/g1/hardware_profile01/archived_resolved.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
