# 2026-12-09 -- ST-1B implementation and incomplete acceptance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PLANNING-STEP1-DIAG-20261208
- subtask: ST-1B
- base_revision: cde4ea29849c6358d4fa19a883a5cf6a5e30500a
- started_at: 2026-12-09T08:26:17+08:00

## Summary

Implemented additive observability, direct adopted witnesses and isolated G0 profile/build. Acceptance remains open because measured overhead is 7.186%, above the frozen 5% gate.

## Requirement

Frozen ST-1B plan plus generation-2 user permission for diagnostic memory growth. No cap, eviction, pinned ownership, candidate/search or safety-policy changes. Do not close passing until all acceptance gaps are resolved.

## Changed

Stage timing and scheduler/preparation boundaries; exact scan intervals; diagnostic witness provenance through atlas/aperture/local branches and certificate metadata; explicit G0 profile; focused tests and report. Original cancelled ST-1A acknowledged. Generation 2 owns this continuation.

## Verification

- Installed focused regression: 191 passed, including ST-1A 8/8.
- New behavior suite: 6 tests, two consecutive installed passes.
- Frozen five-scenario A/B: four outputs identical; fixture coverage limits in report.
- G0: 12-package isolated build, 299 Python modules and 67 published assets zero drift, 6 native Build IDs, all 13 launch settings match.
- Primary install pre-G0/post-verification inventory: 0 changed files; no whole-task pre-source-test inventory exists. Zero Gazebo launches.
- Final short control overhead: +7.186%, FAIL; diagnostic profiling retained. Weakref ownership correction does not meet the overhead bar.

## Result

Open, not passing. Source and evidence are reviewable; do not call agent_complete with pass. Further work: overhead reduction, broader replacement/eviction A/B fixture coverage, native-cap parameter resolution, and explicit treatment of the late primary inventory.

## Pointers

- docs/status/PLANNING_STEP1B_OBSERVABILITY_G0_20261208.md
- docs/status/evidence/planning_step1b/20261208/manifest.json
- docs/agents/discuss/2026-12-09_0830_planning-st1b-observability-g2.md

## Continuation result — 2026-12-09

Technical gaps closed: +4.2044% controlled overhead; 194 installed tests; eight behavior
controls twice; baseline/current replacement and actual eviction summaries identical;
exact accounting graph equivalence; runtime native cap 50000 verified without solving.
G0 has zero drift; primary install continuation inventory has zero changes. Historical
whole-task inventory still missing, so final lifecycle outcome is blocked, not pass.
See report continuation section and closure01/manifest.json. Only accounting fast paths
and focused tests changed in this continuation; no budget or ownership changes.
