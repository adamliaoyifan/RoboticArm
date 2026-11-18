# 2026-11-18 -- Three-class acceptance prerequisite repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: ACCEPTANCE-PREREQUISITE-REPAIR
- base_revision: c8a07a080a3f17eab53cac1b1e504ac3fd46c60a
- started_at: 2026-11-18T13:34:08+08:00
- completed_at: 2026-11-18T13:49:47.002601+08:00

## Summary

Revalidated the existing inventory/PF-A1 retirement fixes and implemented a
wall-clock production rehearsal coordinator. Updated the existing regression
skill with this failure's decisions. Product runtime and other agents' dirty
source bytes were preserved; no simulation was launched by this repair.

## Requirement

Execute docs/plans/ACCEPTANCE_PREREQUISITE_REPAIR_20261118.md at 1f1cb2d4,
then freeze and dispatch read-only Claude acceptance generation 3.

## Changed

- scripts/production/rehearsal.py: typed no-motion invocation of the existing
  one-shot runner; bounded wall time and cleanup; retain every attempt; retry
  only the documented URDF/controller-manager symptom with unchanged inputs,
  complete capture, zero residuals and no scored work. Unknown failures stop.
- scripts/production/test_rehearsal.py: actual coordinator CLI, unchanged bytes
  in an isolated workspace, with a synthetic one-shot subprocess producer.
- Existing production docs/lifecycle pointer and regression skill updated;
  no new skill, registry, ROS IDL, launch-order or package-install change.
- Only the owned lifecycle hunk was committed; the pre-existing unrelated
  missing-historical-dump edit remains in the shared working tree.

## Verification

- scripts/production/run.sh python3 scripts/production/test_source.py focused suite: 76 parent
  cases, 75 subtests, zero failures/errors/skips. Coordinator then extended for
  source additions and cleanup timeout: final coordinator03 has 18/18 parents.
  Final code coverage is 60 unaffected parents plus 18 coordinator controls
  across those executions, not a claimed single 78-case run.
- Official frame baseline exit0 and migration exit2, 50/50 geometry, 27 pending;
  existing official-CLI F19/F24 restored-pointer controls pass without fake proof.
- Official PF-A1 CLI: actual workspace exit0; synthetic aliased GetCurrentBox in
  an online consumer exit1, blocker online_getcurrentbox at lines 1 and 2.
- Skill quick_validate exit0; agent contract check pass; committed whitespace
  check pass. Commands, JUnit, producer inputs, manifests and logs retained.
- Gen3 independent parent-set collection: 455 unique cases, archived exact IDs.
- Before/after hashes of 2,629 existing source/script files show only the two
  owned production Markdown files changed. No product source changes.

## Result

- pass at df5c4e5e1f3e130e240fddb122ac33cf645e2c88, limited to the prerequisite repair and synthetic controls.
- No underlying vendor transport-race fix or exclusion of refactor causality
  is claimed. Real startup and full three-box workflow await Claude gen3.

## Pointers

- docs/plans/ACCEPTANCE_PREREQUISITE_REPAIR_20261118.md
- docs/status/evidence/acceptance_prerequisite_repair/20261118/verification.json
- docs/status/evidence/acceptance_prerequisite_repair/20261118/cp2_expected_final.json
- docs/agents/discuss/2026-11-18_1333_acceptance-prerequisite-repair-g1.md
- .agents/skills/elfin-regression-closure/SKILL.md
