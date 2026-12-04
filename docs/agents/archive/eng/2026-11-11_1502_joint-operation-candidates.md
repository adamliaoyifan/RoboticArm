# 2026-11-11 -- Target-guided measured operation candidates

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: 6df7df34
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Target-side tool hints now propose observed eccentric contacts; actual directed
quality results compose exact two-endpoint candidates and private phase scenes.
Root preparation and production execution adoption remain unfinished.

## Requirement

No inferred support or replacement of measured normals. Keep complete physical
footprint/margin and actual quality, preserve exact nominal box centres/orientations,
use the same G at both ends, freeze uncertainty once and retain other obstacles.
A finite geometric scan cap means incomplete search, not unreachable space.

## Changed

- Back-project target tool hints (current FK or qualified atlas poses) through
  the requested placement and measured pick box into observed UV/direction.
  Clip preference to the physical footprint's full grid bounds and perform
  bounded whole-observed-support checks. Success creates only a query proposal.
- Actual quality receipts determine G, frozen geometry, exact settled target,
  container-up release gap and two endpoint tool poses. Pick references retain
  measured normal; entry and post-release exit use existing clearance helpers.
- Explicit pickup association refuses same-ID conflicting geometry before any
  private replacement. Source scenes and unrelated objects remain unchanged.
- Exit proposal padding has one owner in waypoint_generator; RouteProducer
  retains the imported public name/behavior. Candidate construction does not
  import the RouteProducer orchestrator. Existing envelope config comments now
  describe the approved nonparallel two-sided enclosure.

## Verification

251 tests passed, two existing optional tests skipped. All 23 new cases passed:
4 target yaws, off-centre physical margin, 2 measured normal attitudes, complete
quality-to-candidate-to-generated-endpoint-request CDR, unchanged source and all
three private load scenes; opposite directed tool hints, missing support/cap,
real quality rejection despite geometric containment, and pickup identity
conflicts. Native endpoint input composition uses the frozen envelope-relative G
while preserving both actual nominal tool poses. Clearance proposals match the
existing anchor_plan in behavior tests.

One runner wiring attempt named a nonexistent old route test and ran zero tests;
its failure log/manifest remain durable. Corrected discovery uses the actual
waypoint suite. This is not a product failure or a scored deployment unit.
No native path generation, deployment latency, success-rate or capacity claim.

## Result

Candidate-construction prerequisite committed at `e3fb270a`. Caller still must admit slots
against pinned OCC/hull/stacking. Continue root PrepareJointOperationV2 input
collection/production callback, structured atlas consumer and actual execution
barriers. Shared deployment cleanup is still unfrozen; old atlas unqualified.
Existing ST-3 claim remains open.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/candidates_03/`
- `src/luggage_planning/luggage_planning/joint_operation_candidates.py`
- `src/luggage_planning/test/test_joint_operation_candidates.py`
