# 2026-11-16 -- Packing call route consolidation

- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open

## Summary

Implementing approved S0-S5 on `refactor/packing-call-route-consolidation-20261116`. Plan frozen at `faef8b36`. User confirmed measured settled support plus complete release enclosure admission; no margin changes.

## Changed

- Canonical ROS-free geometry extracted below both consumers, preserving class identity through imports.
- Call inventory records 335 static edges across 341 files, with evidence tiers; no runtime claims.
- Shared oriented release-volume admission under development; source/install schema rebuild pending.

## Verification

- Shared geometry, transport and unchanged uncertainty family: 91 passed (`scripts/production/test_source.py`, exact selectors in evidence log).
- Broad integration tests identified old IDL and old fixture assumptions; fixes/rebuild pending. No live motion started.

## Pointers

- `docs/agents/discuss/2026-11-16_1804_call-route-consolidation.md`
- `docs/plans/CALL_ROUTE_SCHEMA_DIFF_20261116.md`
- `docs/status/evidence/call_route_consolidation/20261116/`

## Progress 2026-11-16 18:48

- Commits `cffc2c23`, `a2fdf8ce`: shared canonical geometry and actual-grasp
  release-envelope admission. Existing geometric uncertainty numbers unchanged.
- Production closure build01 passed with no source changes during build.
- Selected bound-admission/refresh/query tests: 82 passed; entry/preparation
  tests: 119 passed. These do not prove full Gazebo or hardware migration.
- User approved phased isolated pickup after locating Cartesian execution
  refusal and unloaded-only retreat certification. Build/driver migration and
  shared native initial-support treatment are now under implementation/test.
- build02 in progress to regenerate phased Build/IK type support.
