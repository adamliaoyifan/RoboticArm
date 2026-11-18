# 2026-11-18 -- Acceptance prerequisite repair before generation 3

## Scope and ownership

- Parent: POST-REFACTOR-ACCEPTANCE-20261118.
- Subtask: ACCEPTANCE-PREREQUISITE-REPAIR, generation 1.
- Owner: eng/codex/gpt-6; CLI codex.
- Base: c8a07a08; exact plan revision is the commit introducing this file.
- Dependency: FRAME-INVENTORY-REPAIR generation 1, pass at 81840996.

Implement the user's three-class repair, then dispatch read-only Claude gen3.
F19/F24 retirement and PF-A1 obsolete-structure removals already exist: verify
them instead of restoring or rewriting them. Preserve other agents' dirty work.
Product algorithms, launch ordering, geometry, profiles, thresholds, dependencies
and packaging remain unchanged. No live simulation is needed for this repair.

## Implementation and acceptance

| Unit | Required behavior | Verification and expected result |
|---|---|---|
| Retired references | Current inventory accepts surviving sources; restoring either retired pointer is refused | Existing test_frame_contracts.py official-CLI healthy/F19/F24 controls, all pass; baseline exit0, migration exit2 with 50/50 geometry and 27 pending retained |
| Obsolete structural checks | PF-A1 allows implementation-name/layout changes and rejects direct privileged interfaces in online consumers | Existing PF-A1 and cargo-instance tests all pass; actual PF-A1 CLI workspace exit0 and synthetic online GetCurrentBox alias exit1 with named blocker |
| Rehearsal budget | Production-only coordinator invokes the existing no-motion runner until ready or wall-clock stop; no fixed attempt cap; every failure retained | Real coordinator CLI in a synthetic subprocess fixture: immediate healthy, known-startup-failure then healthy, deadline exhaustion, missing capture, residuals, artifact drift, accidental scored stage and unrelated failure. Positive cases exit0; negatives nonzero at the corresponding reason, with no extra launch after unsafe evidence |
| Experience | Update the existing regression skill with retirement/current-consumer and rehearsal/scoring decisions, linking canonical policy and concrete command | skill-creator quick_validate exit0; references resolve; no additional skill or registry |

Run focused checks once with JUnit, raw stdout/stderr and command/identity records
under docs/status/evidence/acceptance_prerequisite_repair/20261118/. A failed
offline case is preserved before fixing and rerunning that affected check.
Use production/run.sh plus production/test_source.py for ROS-dependent tests.
Run scripts/production/test_simulation.py with the new coordinator tests to
cover the unchanged one-shot runner boundary. All collected parent cases must
execute with zero failures/errors/skips; subtests are reported separately.
These synthetic controls measure retry/refusal behavior, not Gazebo reliability.
Resource limits: offline suite 1200s, controls 120s per invocation, no scored units.

The coordinator must keep failed attempts and elapsed times, require unchanged
build sources/profile/tool inputs, complete capture, no residuals and no scored
work before retry. Only the documented URDF/controller-manager startup symptom
is automatically retried; unrelated failures stop. A wall-clock interruption
must allow bounded owned-runner cleanup and cannot become a successful attempt.
No underlying transport-race fix or exclusion of a refactor regression is claimed.

Commit the repair and evidence, record the passing Result, then freeze a new
generation-3 plan against that commit. Supersede gen2 prospectively; preserve
its blocked Result and raw attempt02. Claude remains prohibited from modifying
source/tests/config/tools/dependencies/thresholds. Gen3 must separate scoped
O/RGB-D qualification, startup observations and unrelated hardware/migration
debt, and must retain the original single three-box scored-run budget.

## Pointers

- docs/architecture/validation.md
- .cursor/rules/sim-lifecycle.mdc
- .agents/skills/elfin-regression-closure/SKILL.md
- docs/agents/reviews/2026-11-18_1322_acceptance-contract-maintainability.md
- docs/plans/POST_REFACTOR_ACCEPTANCE_G2_20261118.md
