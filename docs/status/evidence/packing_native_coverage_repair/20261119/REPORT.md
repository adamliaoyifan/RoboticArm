# Native coverage repair — engineering result

Product implementation: b416fe72efa1ea2828612bec0be42b35962a8dd6.
Approved plan: 5acef11e, PACKING_NATIVE_COVERAGE_REPAIR_20261119.md.
Engineering PASS; live original3/mixed qualification pending a new generation.
Historical g3 remains FAIL1/3; this report does not rescore it.

## Demonstrated mechanism and repair

g3 nominal producer attempts were mistaken for native coverage. Box2 dispatched
ten native bindings over eight exact poses, all in deep floor/upper regions.
Middle/shallow nominal representatives were rejected, while faster deep frontier
production consumed shared slots. The new regression against old code produced
deep/deep/deep instead of deep/middle/shallow, and missed later region members.
Both failures are preserved in baseline/tests.log.

SearchSchedule now owns admitted-region opportunities: advance one region until
an admitted candidate, exhaustion or its share of remaining phase time. Progress
and refusals do not finish a turn. Time deferral retains the cursor; phase expiry
retains a newly admitted candidate for continuation. No heavyweight scene is
queued. Slots charge at actual dispatch; native/branch/time limits are unchanged.
The small placement_coverage module orders existing poses by progressive spatial
subdivision. Preparation interleaves those poses with its existing grasp-bound
frontier, using the same measured contact and unchanged exact admission.
No future box data, new safety threshold, Atlas hard gate or rounded identity.

## Current-input replay and limits

replay_g3.py verified26/26 actual bound-admission records with exact captured
map, geometry, transforms and solver parameters. Progressive probes use only
existing g3 measured-grid poses and the first captured contact geometry in each
floor region. Deep/middle/shallow admitted after1/2/1 checks; ordering546/3778/2844
poses cost approximately0.003/0.026/0.020s in one sample. These are admission-only
measurements, not native motion or full preparation replay. The current feasibility
of GEN6's old winning point, capacity and live success rate remain not_evaluated.

## Verification

- offline_final/:1221 collected=executed parent tests,153 passing subtests,
  zero failure/error/skip; check_test_identity.py handles class-qualified IDs.
- native_final/:8 real generated-ROS/native preparation controls pass, synthetic
  robot/measurements only; full-plan, five final-map/state changes, busy and short
  deadline controls; retained receipts and fixture teardown.
- build/:15 packages, exit0,10.82s, concurrent_changes=[], installed Python syntax
  checked; install.json:283/283 pass, all retired interfaces still absent.
- New controls cover delayed production, occupied/outside original proposals,
  later interior targets, exhausted/continuously unresolved regions, phase
  handoff, cancellation and exact deterministic spatial membership.
- Existing incumbent/certification/cap/unknown-map controls remain passing.
- Skill validation and agent-contract validation pass. All earlier failed test
  attempts retained: check03/04 had an incorrect expected rejection label in the
  strengthened fixture (nominal outside_hull occurs before release-envelope
  checking), corrected without changing the predicate. The initial XML identity
  comparison omitted class names; its incorrect report is retained separately.

## Prevention ledger

| Failure | Enforced prevention | Boundary of claim |
|---|---|---|
| Producer rotation mistaken for native fairness | Actual native-region assertions and admitted-opportunity scheduling | Does not prove a region contains a reachable solution |
| Rejected representative hides interior work | Mixed occupied/outside controls and progressive existing-pose traversal | Finite slots can still stop before every pose |
| Historical winning target presumed feasible | Exact current-map admission replay and explicit motion not_evaluated | Requires native/live evidence before success claims |

Closest architecture and existing elfin-regression-closure skill updated. New
evaluation is read-only, original3 once before mixed seeds; no engineering scored
launch. Existing unrelated dirty files are preserved and archived by the freeze.

## Artifacts

Commands and elapsed times: offline_final/*_command.json, native_final/command.json,
build/manifest.json. Failure signatures: baseline/tests.log, check03/,check04/.
Replay: replay_g3.py, replay_g3.json. Freeze and exact next-evaluation commands:
freeze/identity.json, evaluation/commands.json, evaluation/evaluator_contract.json.
