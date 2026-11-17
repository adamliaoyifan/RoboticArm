# 2026-10-08 -- Contract corrections, then one frozen n=2

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Corrects `2026-10-07_2330_two-box-commit-confirm-n2.md`. Code freeze is
`f544800` on `integration/st09-converge-i-g3-fix` (install check: 0
source/install differences, dirty 0). No planner change.

## What run 06 may be called

One complete n=2 on the deploy layout with the confirmation gate on. It shows
the current stack can place the second box, not only an offline plan. It does
not sign stability, n=3, or S6/S7. It does not mean every original acceptance
gate passed.

## 1. Acceptance gates that are not the old ones

- `evidence_points >= min_evidence_points` (min is 3) shows the confirming
  view saw that many points in the committed box. It is not sensor coverage
  of the footprint. Commit-mode acceptance sets `sensor_coverage_gate` to
  `not_applied_commit_mode` and lists `GT_SENSOR_COVERAGE` under
  `sensor_coverage_not_applied`. The ratio stays in `gt_reference` and is
  reported. A pass does not claim the 0.40 coverage gate.
- Floor-through no longer uses half a cell. The occupancy cell is 0.05 m
  (50 mm). Half a cell is 25 mm. Candidate edges sit on grid lines and the
  reference edge does not, so a candidate that stops on the outer line
  overlaps the box by whatever fraction of that cell the measured edge
  occupies, in (0, 50) mm. That overlap contains no complete cell. 25 mm
  does not separate those fractions: replay of run 04 box 0 has max overlap
  43.4 mm (14 slivers), which a 25 mm cut would count and a full-cell rule
  does not. Run 05 box 0 max overlap is 0.7 mm (18 slivers). Both are
  "no complete cell"; the recorded `floor_through_max_overlap_m` is what
  distinguishes them. The gate counts a candidate only when the overlap
  contains one full 50 mm cell. Tests cover a 0.7 mm fraction, a 30 mm
  fraction (not counted; a 25 mm cut would count it), and a one-cell step
  (counted).

## 2. Acquisition stamp

With the gate on, a commit records the node clock on the pending change
only. It does not copy that clock into `acquisition_stamp_ns`. Stamp <= 0
still means no sensor acquisition. An unloaded observation route may run
on a `release_integrated` map in that state (`why_allowed` is
`unloaded_observation_before_acquisition`). Placement still refuses it.
The gate-off path still writes the node clock into the acquisition field;
that path is not the confirmation flow under test.

## 3. Run 05 grasp size, from the dump that exists

The authorizing DetectLuggage was not the hold row. The detector window
marks stamp 130.285 `pca_source=measure` `selected=true` (10168 points,
support ok). The hold row at 129.691 is `selected=false` with
`DETECT_SUPPORT_STAMP_MISMATCH`. `hold_track_skipped` is 0 because that
one detect call returned the measure sample. `add_scene_box` and
`sync_detected_pickup_box` both take that same message; the spawner log
records measured 1.256 x 0.415 x 0.277. There is no second frame swap in
the driver after authorization. The join classifier's
`post_epoch_not_measure` / `hold_track` is the first post-epoch join, not
the authorized frame. The dump does not store size on the window row, so
it cannot show whether the 1.256 m width was computed from the 130.285
cloud or copied inside the detector. That is not attributed to the
tracker, and the size was not replaced by a catalog value.

`f544800` records, on every pick, `authorized_pick`: message stamp and
size, the selected window row (now including `size_wdh` and `pca_source`),
and whether the scene AABB matches the message. The next failure of this
kind can be joined. This note does not diagnose it further.

## B suite, by test id

Compared `a5842a4` with `f544800` parent state (the tree before this
freeze; B files were unchanged by `f544800`). Same six failures:

- `test_fake_cert_isolation.py::TestFakeCertifierIsolation::test_advisory_result_is_recorded_not_embedded`
- `test_fake_cert_isolation.py::TestFakeCertifierIsolation::test_fake_certificate_cannot_enter_any_route_field`
- `test_fake_cert_isolation.py::TestFakeCertifierIsolation::test_route_identical_with_and_without_fake_certifier`
- `test_place_targets.py::TestNamedNegatives::test_expired_attachment`
- `test_state_conditioned_search.py::TestFrontierContinuation::test_frontier_solved_node_is_tried_first`
- `test_state_conditioned_search.py::TestSearchOutcome::test_budget_exhaustion_is_search_incomplete_with_open_goals`

`a5842a4` also failed three that pass on the later tree:

- `test_route_matrix_freeze.py::test_case_ids_repeat_and_match_the_frozen_split`
- `test_route_matrix_freeze.py::test_reference_only_does_not_score_baseline`
- `test_route_matrix_lineage.py::test_dev_zero_goal_case_needs_the_joint1_branch`

A count of 6 against 6 would have hidden that.

## Frozen n=2 gate

One fresh process, `ROS_DOMAIN_ID=7`, `gui:=false`, `M3_REQUIRE_CONFIRMED_MAP=true`,
`s5_m3_run.sh --n 2 --sequence carryon,standard`, commit `f544800`, no edits
after this section.

Pass means all of: live container TF matches `scene_tf_deploy`;
`verify_layout_branch` rc 0 (deploy-sim atlas, lattice winner); both boxes
placed, inside the hull, payload retained; confirmation `confirmed` with
evidence points at least the recorded minimum on each cleared token;
`floor_through_candidates == 0` under `full_occupancy_cell`; revision
handoff joins through the commit; `m3_verdict.status` is `pass`.

Report, and do not treat as the coverage gate: footprint sensor ratio,
`floor_through_max_overlap_m`, `floor_through_slivers`.

If that run passes, one n=3 (`carryon,standard,carryon`) on the same
commit with no code change. Two passes are repetition of this scene, not
a success rate. If the n=2 does not pass, do not start n=3.

## Result

Run 07 (`2026-10-08_m3_n2_run07`, commit `f544800`, dirty 0) meets the frozen
n=2 gate. `m3_verdict.status` is `pass`. `verify_layout_branch` rc 0.
Live container TF matched the deploy scene. Winners: box 0 lattice slot 656,
box 1 lattice slot 57, atlas
`reachability_atlas_deploy_sim|s20_container_collision_aware|35f15c4c…`.

| | box 0 | box 1 |
|---|---|---|
| xy / z error | 6.3 mm / −0.85 mm | 2.3 mm / −0.85 mm |
| confirmation | token 1, 105 points, min 3 | token 2, 123 points, min 3 |
| floor-through cells | 0 | 0 |
| max overlap (reported) | 0.40 mm, 18 slivers | 0 |
| sensor cells / footprint | 17 / 80 | 0 / 117 |

`sensor_coverage_gate` is `not_applied_commit_mode` for both cases. Box 1
would fail a 0.40 coverage gate; that gate was not applied. Bag: revision 2
is `release_integrated`, `acquisition_stamp_ns` 0, pending `stamp_ns`
95358000000; the next measured revision carries stamp 110683001000. The
commit clock was not written as the acquisition stamp. Both picks:
`authorized_pick` stamp and size match the selected window row, source
`measure`, scene size matches the message.

Run 08 (`2026-10-08_m3_n3_run08`, same commit, no edits) does not pass.
Boxes 0 and 1 placed and confirmed. Box 2 failed `PLACE_PLAN_traverse`
with segment message `QP_START_STATE_MISMATCH` while carrying, after a
certified route (slot 15, `route-lattice-7d5d9995d926`). Verdict
`not_evaluated` because that case has no integration measurements. Its
authorizing frame was `measure` and the scene size matched that message
(0.505 x 0.362 x 0.247 m). No further run and no code change.

Two starts were not both passes. Run 07 repeats the deploy-layout n=2
scene once under the frozen rules. It is not a success rate, and n=3 is
not signed.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> One complete n=2 on the deploy layout with the confirmation gate on. It shows
> the current stack can place the second box, not only an offline plan. It does
> not sign stability, n=3, or S6/S7. It does not mean every original acceptance
> gate passed.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_0030_contract-freeze-n2.md`
