# 2026-11-13 -- Exact pickup association acquisition inputs

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-ASSOCIATION-INPUTS
- base_revision: d6e2a276e6268a295bd033a9ab80af039518ac53
- started_at: 2026-11-13T21:46:41+08:00
- completed_at: 2026-11-13T22:05:00+08:00

## Summary

Retain exact optional RGB and all reported candidates for later conditional
unique matching. Implemented/committed in an isolated worktree; main frozen
production source/install remains unchanged.

## Requirement

Generation1 source/interface scope and finite acceptance in the indexed plan.
No identity decision, support fusion, sensing threshold or motion changes.

## Changed

- PickupViewEvidenceV2 wire plus evidence/service/evaluator and detector boundary.
- New pickup_view_association.py and ros_pickup_association.py focused modules.
- Focused behavioral tests, closest architecture and installation module checks.

## Verification

`python3 docs/status/evidence/loading_tolerance_go/20261113/run_isolated_view_inputs_gate.py build01 --stage build`: fresh isolated luggage_msgs build passes.

`ACQUISITION_UNAVAILABLE_REPLAY=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/loading_tolerance_go/20261113/o_three_box_07/domain_callback_replay python3 docs/status/evidence/loading_tolerance_go/20261113/run_isolated_view_inputs_gate.py wire03 --stage wire`:133pass/1explicit latency skip,36CDRs, actual ROS RGB-bearing service and terminal workers, no source drift/capture errors. Prior gates retained.

Not run: whole production/native consumer rebuild and simulation with this wire;
requires coordinated integration, not partial deployment. No performance claim.

## Result

Scoped source/interface pass at5fab66ce in /tmp/elfin_loading_view_acquisition.
No final S2, unique matching, recovery, G/O parity or complete goal claim.

## Pointers

- docs/plans/LOADING_S2_VIEW_ASSOCIATION_INPUTS_20261113.md
- docs/agents/discuss/2026-11-13_2146_loading-s2-view-association-inputs.md
- docs/status/evidence/loading_tolerance_go/20261113/VIEW_ASSOCIATION_INPUTS_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261113/view_association_inputs/wire03/result.json
