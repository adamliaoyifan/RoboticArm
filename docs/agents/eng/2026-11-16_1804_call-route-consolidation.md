# 2026-11-16 -- Packing call route consolidation

- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: done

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

## Progress 2026-11-16: shared services and observed baseline

- build04 one complete-model O/Depth run: THREE_BOX_PASS, all COMPLETE/terminal,
  no payload retained; autonomous third-box stacking. Owned stack stopped and
  residual list empty. See `three_box01/audit.json`; physical coverage separately
  reported, no hardware qualification or perception tuning.
- Shared read-only context/payload/planner now under `standalone/`; Select/Probe
  use whole-operation native ports and complete O provenance. Build reuses it.
- Explicit hardware packing / isolated pick / diagnostic compositions; no
  PlanMotionV2 registration in production or read-only diagnostics.
- Shared-service selection 273 tests passed; planner-core selection 8 passed.
  Failed intermediate fixture/import runs preserved under `offline/`.
- build05 passed, new Select/Probe type support regenerated. Later source edits
  need another stable build. G2/R1/R2 and final integration remain open.

## Progress 2026-11-16 20:20

G2 96 entry units / 384 controls passed; R1 actual five-profile census passed;
R2 eight real ROS calls against actual O/native core passed with zero effects.
Full focused contracts 202 passed. Compute exposed an O content digest that
incorrectly included request/acquisition provenance: fixed with behavioural
assembly tests, preserving acquisition age and all actual content changes.
No geometry, perception or policy tuning. Original product/harness failures
are retained, with different causes distinguished in the progress report.
Fresh stable build/install and final-revision three-box integration remain.


## Final result 2026-11-16 20:38

Source `341f0cc3` / stable build08: final autonomous O/Depth three-box functional
regression passed once, third box naturally stacked. Three COMPLETE terminal
results, no payload retained, active operation null; capture complete, no
missing evidence, residuals empty; owned sim stopped. Install08 261 passed.
Final focused contracts 202 passed; G2 96 units, R1 five profiles, R2 eight actual
ROS calls. Counts overlap and are not reliability estimates.

Physical penetration qualification is not_evaluated: retained pair/phase
occurrences and bounded coordinate examples do not provide full penetration
depths. Known enclosure coverage remains recorded. No arm contact pair was
recorded, no hardware movement or perception/policy/margin tuning performed.
Legacy service registrations retired; historical IDL/offline tool deletion is
explicit remaining debt. See the final progress and retirement reports.
