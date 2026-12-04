# 2026-10-07 -- Confirmation uses the integrating view's own points

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Supersedes the contract text in `2026-10-07_1420_confirmation-transition-token.md`
(that note's footprint-sensor-hit rule is withdrawn).

## Summary

Review finding: a stale sensor cell already inside the footprint can clear a
pending placement if confirmation reads the accumulated map. A newer frame
timestamp does not prevent this. Confirmation now reads
`result["observed_points"]` (this integration's downsampled kept points), not
the map.

Contract (enabled path only, `require_confirmed_map:=true`):

- A record clears only if it existed when the integration began
  (`token <= token_at_start`), the frame stamp is strictly later than the change
  stamp, the request is `settled`, and at least `MIN_EVIDENCE_POINTS` (3) of this
  view's own points lie in the upper half of the committed box (XY margin
  0.03 m, Z from box centre to top + 0.03 m).
- Upper half only: when stacked, the lower box does not count as evidence.
- Evidence means presence at the committed pose. It does not confirm the full
  geometry; geometry remains the committed ledger record.
- Events with no footprint (`box_removed`, disturbance, hand edit, container
  pose change) are not confirmable by any settled integration. They stay pending
  (`pending_changes[].confirmable=false`) until `clear()` (reset, or return to
  static empty). They are not claimed as supported.
- Evidence thresholds (3 points, margins) are not calibrated online. Check
  `last_settle.evidence_points` in the rehearsal.
- Default-off flows are unchanged, not repaired.

Negative tests (`test_occupancy_confirmation.py::TestOldEvidenceIsNotConfirmation`,
real `CargoVolumeMapper`): a stale sensor cell sits in the footprint column and
`footprint_sensor_hits >= 1` on the accumulated map; a frame that sees elsewhere
leaves pending; a later frame on the footprint clears it. A stacked box is not
confirmed by the lower box. Unconfirmable events stay pending.

Entry-gate regression found by whole-chain run: the request surface has no
`map_source`, `placed_count` or stamp, so judging them there gave
`MAP_STALE acquisition_stamp_required`. The entry gate now refuses only pending
state; freshness stays per-candidate on the mapper's authoritative snapshot.
Regression test added.

## Evidence

- Unit: perception 44, gazebo 23, C/D 80, I 171 passed apart from the three
  below.
- Whole-chain tests run in a clean env (`env -i`, `install-st09`). In a mixed
  overlay they silently skip (`WRONG_OVERLAY`); that earlier "pass" was invalid.
- Install: clean `colcon build --build-base build-st09 --install-base
  install-st09 ...` then `scripts/st09_i/check_install_matches_src.py`; 0
  problems.
- Three failing tests (attachment expiry in `test_acceptance_evidence`,
  `test_trajectory_certifier`, atlas replay fixture) fail identically at pristine
  HEAD `42f80e3` (checked in a separate worktree), so they are baseline
  failures by measurement, not by "I did not touch that code".

## Not established

- `test_carry_fault_live` fails in the clean env with `QP_START_STATE_MISMATCH`.
  No baseline: HEAD fails earlier with `PICK_CONTRACT_UNAVAILABLE`. Not claimed
  baseline and not attributed to this change.
- `test_two_box_full_loop` failed once, passed alone and in another combined
  run. Cause not isolated.
- `test_carrying_scene_is_unchanged_by_unloaded_edge_build` had digest
  mismatches in earlier combined runs (about 1/12 and 1/3). Not reproduced in
  200 isolated runs, nor 120 whole-file runs under the install overlay, at either
  HEAD or the modified tree (0 failures each). Cause not isolated; I make no
  claim that the change is or is not involved.
- Online two-box rehearsal and n=3 have not run.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/occupancy_confirmation.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/cargo_view_integration.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/test/test_occupancy_confirmation.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-st09-converge-i/scripts/st09_i/check_install_matches_src.py`

## Rehearsal attempt A (2026-10-07, commit 07beb45, install-st09 check 0 problems)

Command: `scripts/frame_migration_st09_rehearsal.sh --install install-st09 --out
/tmp/elfin-st09-converge-i/docs/status/evidence/two_box_confirm/2026-10-07_rehearsal_a`.
Startup ready, one `/clock` publisher, stack stopped, no residual processes.
Not scored.

Observed: box 0 (`carryon`, empty bin, `map_source=static_empty`) ended
`PLANNING_BUDGET_EXHAUSTED`: 110 of 768 candidates tried, all `IK_UNAVAILABLE`
(`no IK goals refined`), `atlas.loaded=false reason=disabled`, probe `probed=0`.
The second box was never reached, so no map-confirmation decision ran
(`require_confirmed_map` was true but nothing was released). This run is neither
evidence for nor against the confirmation contract.

Also observed: this script drives `motion_occ_eval_driver.py` (n=2 within one
frame-runtime session), not the `s5_m3_run.sh --n 2` pick/place/release flow
that earlier G2/G3 work used, and `s5_m3_run.sh` does not pass
`require_confirmed_map`. Which profile counts as "the two-box rehearsal" for
this gate is unresolved. Hypothesis (unmeasured): atlas disabled in this profile
causes the IK failure.
