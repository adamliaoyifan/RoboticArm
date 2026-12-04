# 2026-10-07 -- Two-box n=2 with the confirmation gate on (deploy layout)

Superseded claim: see `2026-10-08_0030_contract-freeze-n2.md`. Run 06 is one
successful n=2 on the deploy layout with the gate on. It does not sign
stability, n=3, or S6/S7. `evidence_points` is not sensor coverage. The
half-cell floor-through cut is withdrawn. The commit clock is not an
acquisition stamp.

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Continues `2026-10-07_2130_deploy-layout-two-box-n2.md`. Worktree
`/tmp/elfin-st09-converge-i`, branch `integration/st09-converge-i-g3-fix`,
commits `5ea5569`, `ab3f35f`, `8add5d4`, `51f37c2`, `545ae79`.
Evidence (local, gitignored): `docs/status/evidence/two_box_confirm/2026-10-07_m3_n2_run0{1..6}/`.

## Live runs (6 of at most 10)

| run | result | cause |
|---|---|---|
| 01 | fail FLOOR_THROUGH | gate off (M3 never committed to the mapper) |
| 02 | crash | `NameError` in the commit hook; fixed, offline test added |
| 03 | GOTO_FAILED | after commit the map had stamp 0 and a pending change; the post-place observation move was refused (MAP_STALE) |
| 04 | fail | GT footprint AABB ignored box yaw; evidence chain did not join through the commit |
| 05 | fail | box 0: 0.7 mm edge touch counted as floor-through. box 1: `BUILD_FAILED` (see Unresolved) |
| 06 | **pass** | all gates, no failures, `m3_verdict.status=pass` |

## Fixes made

- Mapper: a commit under `require_confirmed_map` labels a map that has no stamp
  with the commit clock; it never refreshes a sensor stamp.
- Revalidator: `allow_unconfirmed` admits a pending change only for unloaded
  observation / named-pose routes (and their `verify_selected`, by the selection
  `purpose`). Place and retreat stay strict; stamp and source rules still apply.
- Reference footprint AABB now uses the box heading in the container frame
  (`rotated_rect_aabb`). A quarter-turned box had swapped extents.
- Floor-through counts a candidate only if it overlaps the GT footprint by more
  than half a grid cell; `max_overlap_m` is recorded. Deep overlap is still
  counted (unit test).
- Acceptance in commit mode: revision chain joins through the commit
  (`commit_revisions.expected == previous output`, `resulting == input`);
  `GT_SENSOR_COVERAGE` is replaced by `evidence_points >= min_evidence_points`
  (`MAP_EVIDENCE_POINTS`). Uncommitted boxes keep the old sensor rules.

## Run 06 (n=2, carryon then standard)

Layout: live `world->container_link` (-1.5, 0.6, 0) yaw pi, error 0 / 0
(`live_layout.json`); `container_transform` identical in both boxes; atlas
`reachability_atlas_deploy_sim|s20_container_collision_aware|35f15c4c...`;
winners `route-lattice-6e370bdb545f` slot 656 (box 0) and `route-lattice-6b02b41075f8`
slot 53 (box 1). `verify_layout_branch.py` rc 0.

Gate, from the bag (`/luggage/cargo_map/surface_2d`): rev 1 static_empty ->
rev 2 `release_integrated`, `occupancy_confirmed=false`, pending `box_placed`
token 1 -> rev 3 `measured`, confirmed, token 1 cleared (104 evidence points,
min 3) -> rev 4 pending token 2 -> rev 5 confirmed, token 2 cleared (128 points).

| metric | box 0 | box 1 |
|---|---|---|
| place pass | yes | yes |
| err_xy / err_z (mm) | 7.4 / -0.85 | 5.8 / -0.85 |
| drift, lost payload | 0, no | 0, no |
| inside inner box | yes | yes |
| segments ok | 10/10 | 10/10 |
| wall time (s) | 116.5 | 125.6 |
| certify / verify (ms) | 543-560 / 610 | 597 / 660 |
| floor-through | 0 | 0 |
| route rows | LATTICE_NO_CHAIN 1, OK 1 | LATTICE_NO_CHAIN 4, ATLAS_SEED_MISS 3, OK 1 |

Overall: place_pass_rate 1.0 (2/2), err_xy mean 6.6 mm, err_z mean -0.85 mm,
handoff 1->2 joined (rev 3), clean-room 0 residuals before and after.

## Unresolved

- Run 05 box 1: `BUILD_FAILED`, MoveIt `START_STATE_INVALID` at `pre_grasp`
  because the planning-scene `pickup_box` was 1.256 m long (true ~0.64 m) and
  collided with `elfin_link1`. The selected perception frame came from
  `hold_track` (10168 points vs 8957 on other frames). Mechanism in the
  tracker not isolated; evidence is `capture_complete=false`
  (`last_boundary` missing), so it is incomplete evidence. Observed once in
  two completed two-box runs (run 04 and 06 picked box 1 fine); no
  success-rate claim. Not caused or fixed by this work.
- Baseline failures unchanged versus HEAD (same test IDs): 5 in
  `luggage_perception/test`, 4 in `luggage_gazebo/test`, 2 in
  `luggage_planning/test`, 2 in `st09_parallel/C`, 6 in `st09_parallel/B`.
  Test IDs were diffed against HEAD for perception, gazebo, planning and C;
  the B suite was compared by failure count only (6 vs 6).
- Not recorded by the script: `/clock` publisher count and camera/inference
  rates. `test_carry_fault_live` and the flaky `test_two_box_full_loop` are
  still unattributed. Evidence-point thresholds are uncalibrated online
  (one run, two boxes).
- The half-cell tolerance and the yaw fix were chosen after seeing runs 04/05;
  run 06 is the first run under the final rules, so it is not an independent
  pre-registered check.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> | run | result | cause |
> |---|---|---|
> | 01 | fail FLOOR_THROUGH | gate off (M3 never committed to the mapper) |
> | 02 | crash | `NameError` in the commit hook; fixed, offline test added |
> | 03 | GOTO_FAILED | after commit the map had stamp 0 and a pending change; the post-place observation move was refused (MAP_STALE) |
> | 04 | fail | GT footprint AABB ignored box yaw; evidence chain did not join through the commit |
> | 05 | fail | box 0: 0.7 mm edge touch counted as floor-through. box 1: `BUILD_FAILED` (see Unresolved) |
> | 06 | **pass** | all gates, no failures, `m3_verdict.status=pass` |

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-07_2330_two-box-commit-confirm-n2.md`
