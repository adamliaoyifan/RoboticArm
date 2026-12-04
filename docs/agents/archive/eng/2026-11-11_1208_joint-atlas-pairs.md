# 2026-11-11 -- Qualified paired atlas proposal prerequisite

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-2-PAIRS
- base_revision: 489aedfc
- started_at: 2026-11-11T11:55:23+08:00
- completed_at: 2026-11-11T12:08:53+08:00

## Summary

Committed `e1d5b45b`: immutable paired atlas proposals and a consumer preserving
the actual transit target, with current carrying checks and online connections.
This closes the paired-reader prerequisite only, not ST-2 or the overall goal.

## Requirement

Require explicit byte-bound offline qualification; preserve original branch
indices and directed sample poses; refine exact requested contact and recorded
transit; try alternative branches and retain contact-only online fallback.

## Changed

- `atlas_proposals.py` binds NPZ/YAML digest and complete frame/model/payload
  identity, exposes cell quality/provenance and distinguishes absent edges.
- `ReachabilityAtlas.branch_proposals` preserves paired-array indices and
  original seed capacities without changing existing query/rejection behavior.
- Consumer checks both endpoints carrying the runtime measured envelope and
  requires an online untimed connection. Timeout discards partial results.
- Frame contract documents container-absolute XYZ, length-only clearances and
  legacy first-branch scalar limits. No historical atlas qualification issued.

## Verification

- 131 passed, zero skipped across focused reader/query, native connection and
  operation contract/binding/barrier suites. Twelve paired port traces retained.
- Paired reader/refine/check/connect fixtures use deterministic behavioral
  doubles; native MoveIt connection is separately exercised by real service CDR.
- First failed quality comparison preserved: float32 representation required
  numerical comparison in the test. No product thresholds were changed.
- Broader frame-migration attempts failed on ROS/package resource setup and
  retired artifact paths. Their incomplete evidence is retained; that broader
  gate is not passed and no deploy_update qualification/performance is claimed.

## Result

- pass at `e1d5b45b` for this prerequisite only. Production RouteProducer/complete
  preparation consumer wiring and an actually qualified artifact replay remain.

## Pointers

- `docs/agents/discuss/2026-11-11_1155_joint-atlas-pairs.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-2-PAIRS/run_06/`
