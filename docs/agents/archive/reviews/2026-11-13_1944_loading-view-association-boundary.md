# 2026-11-13 -- Pickup view association boundary review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

The user confirmed conditional unique stationary-box association after a pre-pick
view, including changed detector IDs. Existing motion execution ends at measured
settling; it does not yet acquire, associate or authorize a new contact. Ordinary
successful plans must continue without requiring this optional recovery path.
This note records source observations at `9f0e64af57d5ce66a3be11eac021dd814b0db2da`;
it does not change claimed task requirements or certify recovery.

## Source observations

- `pickup_view_evidence.py` retains exact contributing depth, region, pinhole
  model and optical-to-world transform. Its runtime wire/digest currently lacks
  RGB and the full detection list for that acquisition.
- `luggage_detector_node.py::_rgb_cb` already retains up to eight RGB arrays by
  primary stamp. `_capture_consumed` uses the exact stamped array for diagnostic
  capture. Reuse that acquisition identity; `_latest_rgb` is not admissible as
  a historical match. Do not introduce another raw-stream synchronization layer.
- The same-frame `YoloDetections` contains all reported 2D candidates. The
  estimator selects one bbox; `DetectLuggage` returns only that selected 3D
  detection. A response array of length one does not establish that the scene
  had only one candidate. A 2D bbox also does not prove box-face support.
- `target_association.py` handles same-frame cloud/mask ambiguity. It does not
  implement cross-view association and must not be repurposed as proof of it.
- `ExecutePickupViewV2` records actual terminal settling. Its action result does
  not establish a new sensor acquisition or increased information.
- The durable ledger currently binds one task to one domain. A verified new
  acquisition must become an authorized alias of that same task, preserving
  original count/deadline. Changing request/domain IDs cannot renew the budget.

## Next coherent implementation boundary

Implement the complete pre-pick recovery continuation: settled action result ->
new exact acquisition -> conditional unique association -> information assessment
on the original physical requested footprint -> original-target reprepare from
actual joints. Extend existing acquisition contracts and cycle ownership rather
than adding an independent execution route.

1. Export optional exact RGB plus all same-frame reported candidate metadata,
   selected-candidate binding and explicit acquisition completeness. Absence,
   eviction, malformed layout or truncation prevents cross-view matching only;
   it must not revoke independently healthy existing contact evidence.
2. Compare observed stationary geometry and actual image evidence under the
   measured acquisition transforms. IDs are correlations, not association
   evidence. Retain competing candidates and per-candidate verdicts. Missing
   overlap, conflicting observations or multiple compatible candidates give
   unresolved/ambiguous outcomes; never synthesize a unique candidate by
   discarding alternatives or by substituting a planned box pose.
3. Matching policy parameters must have named units, provenance and recorded
   values. No allowance may be inferred from map resolution, simulation truth,
   the historical 2 mm example or unmeasured hardware accuracy. Constructed
   tests can use explicitly labelled experimental policies; they cannot qualify
   real matching accuracy. Do not require a calibrated recovery policy for
   ordinary plans that already pass their independent checks.
4. Compare the same world footprint/region before and after. A predicted visible
   area or a larger total support bitmap is not actual information gain. New
   support and directed quality come from the new independent measured domain;
   cross-view support fusion is not needed to demonstrate this continuation.
5. Preserve the original placement and fixed task identity first. Refresh current
   O and actual joints, recheck full support/geometry/payload/trajectory. Only
   then use existing alternate-contact/branch/target ordering if necessary.
   No automatic loaded recovery or suction relationship change is added.

## Verification boundary

A successor dispatch must freeze exact fixtures, policies, commands and expected
outcomes before claiming implementation. Required triggered cases include:
changed ID unique match; duplicate compatible candidates; insufficient image or
geometric evidence; stale/pre-settle acquisition; no same-region gain; useful
new independently admissible contact; blocked view; actual-joint reprepare;
original target retained; count/time preserved through aliases and restarts;
zero budget; pure IK/backend failure producing zero view motions. Every case
requires original acquisition, all candidate verdicts, action/settling receipt,
before/after footprint evidence and final prepare result. Zero triggered samples
means `not_evaluated`. Constructed conformance AND is not a production success
rate. A nominal three-box pass cannot substitute for the triggered continuation.

## Pointers

- `docs/plans/LOADING_TOLERANCE_S2_ACTIVE_VIEW_REFINEMENT_20261113.md`
- `docs/agents/discuss/2026-11-13_1933_loading-s2-o-profile-regression.md`
- `src/luggage_perception/luggage_perception/pickup_view_evidence.py`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `src/luggage_perception/luggage_perception/target_association.py`
- `src/luggage_planning/luggage_planning/joint_operation/view_execution.py`
- `src/luggage_planning/luggage_planning/joint_operation/view_budget.py`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
