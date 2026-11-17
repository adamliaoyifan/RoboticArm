# 2026-10-07 -- Deployment layout check and two-box n=2 run

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

## Summary

Rehearsal a (earlier today) planned on the wrong layout. The driver was started
without `--scene-tf-config`, so it resolved the simulation `scene_tf.yaml`
(container at (1.5, 0, 0)) while the stack ran `scene_tf_deploy.yaml`
(container at (-1.5, 0.6, 0), yaw pi). All 110 tried candidates were
`IK_UNAVAILABLE`. That is a layout error, not an IK or confirmation result.
Slots 639 and 656 come from the deployment layout (`s5_m3_run.sh`), where box 0
wins at slot 656.

Changes (commit `a5842a4`, install rebuilt, 0 install/source differences):

- `scripts/st09_i/check_live_layout.py` + a gate in `s5_m3_run.sh`: the live
  `world->container_link` TF is compared with the scene file before the driver
  starts; exit 5 on mismatch.
- `M3_REQUIRE_CONFIRMED_MAP` passes `require_confirmed_map` to the launch.
- `scripts/st09_i/verify_layout_branch.py`: per box, request container transform,
  atlas identity (deploy-sim atlas + scene file hash), lattice branch, and every
  `last_settle` / `pending_changes` record. It rejects rehearsal a and accepts
  the earlier deployment run.
- `frame_migration_st09_rehearsal.py` now hands its scene file to the driver.
- The driver view trace records `last_settle`, `pending_changes`, `change_token`.

## Run 1 (1 of at most 10): `s5_m3_run.sh --n 2 --sequence carryon,standard`, `M3_REQUIRE_CONFIRMED_MAP=true`

Evidence (local, gitignored): `docs/status/evidence/two_box_confirm/2026-10-07_m3_n2_run01/`.

- Layout: live TF equals the deploy scene (translation error 0 m). Both boxes'
  recorded container transform equals it. Atlas identity is
  `reachability_atlas_deploy_sim|s20_container_collision_aware|35f15c4c...`.
  Lattice branch: box 0 won slot 656 (`route-lattice`), box 1 won slot 53.
- Result: box 0 `carryon` placed, box 1 `standard` placed. `place_pass_rate`
  1.0, no lost payload, both inside the inner box. xy error 7.4 / 4.1 mm,
  z error -0.8 / -0.9 mm, drift 0. Wall time 116.6 / 126.3 s. Verdict `fail`:
  `case[1]:FLOOR_THROUGH` (49 candidates).
- Verified-route probe: certify 576 / 632 ms, verify 637 / 694 ms.
- Box 1 select rows: `LATTICE_NO_CHAIN` x4, `ATLAS_SEED_MISS` x3, then `OK`
  (31.8 s of row time). Map for box 1 was `measured`, revision 2.

## Findings

1. **The confirmation gate was not exercised.** The surface in the bag shows
   `placed_count 0`, `change_token 0`, `pending_changes []` at revisions 1, 2,
   3. The M3 driver's `add_placed` goes to the MoveIt scene manager. It never
   calls `/cargo_map/add_placed_box[_v2]`, so the mapper records no `box_placed`
   change. Only `place_only_eval_driver` and `pack_eval_driver` call that
   service. The run passes with `require_confirmed_map` on, but it says nothing
   about the contract.
2. **FLOOR_THROUGH is reproduced offline and is mostly a metric artifact.**
   Replaying the recorded `surface_2d.json` with the driver's inputs gives 49
   for box 1 and 0 for box 0. The driver passes the AABB of all sensor-occupied
   cells as the occupied patch. With two boxes that AABB (x -0.59..0.21,
   y -0.73..0.27) spans the free gap. Of the 49 floor-level feasible candidates,
   6 overlap an occupied cell (my overlap test counts edge contact; I did not
   inspect them) and 43 overlap none. No earlier two-box run reached the metric
   for box 1, so there is no baseline. I did not change the metric.
3. Not checked in this run: `/clock` publisher count and camera/inference rate
   (the script does not record them). Clean-room check before launch found zero
   residuals; none after.

## Not run

Runs 2 to 10, n=3, and any run where the mapper holds a pending `box_placed`.

## Pointers

- `scripts/st09_i/check_live_layout.py`
- `scripts/st09_i/verify_layout_branch.py`
