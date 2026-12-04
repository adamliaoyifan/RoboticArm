# 2026-10-04 -- ST09-I run10 attach stamp

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Run9 `ATTACHMENT_MISSING` was a zero grasp stamp. `grasp_record` froze
`stamp_ns=0`, and `expire_stale` aged that record from the epoch against
the selector clock, so a live attach looked missing. The grasp now carries
the suction-contact TF stamp from attach. A zero stamp is `STAMP_INVALID`
and is not admitted. A measured stamp inside the 10 s window stays live.
A `box_id` or generation that disagrees with the frozen record is
`ATTACHMENT_REQUEST_MISMATCH`. The select refusal row records the stamp,
age, window, box, generation, digest, incarnation, and live-record counts.

G2 run10 attached and passed select admission. The route then refused
every candidate with `NO_FEASIBLE_ROUTE` (`no IK goals refined`). G3 was
not started.

## Changed

- `src/luggage_planning/luggage_planning/typed_driver_adapter.py`
- `src/luggage_planning/luggage_planning/attachment_provider.py`
- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/place_service.py`
- `src/luggage_msgs/srv/SelectPlacePathV2.srv`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `tests/st09_parallel/I/test_route_producer.py`

Worktree: `/tmp/elfin-st09-converge-i`, branch `integration/st09-converge-i-prep`.
Installed into `install-st09` before the sim run.

## Verification

- `pytest tests/st09_parallel/I/test_route_producer.py tests/st09_parallel/D/test_attachment_provider.py`: 25 passed.
- G2 run10 (`s5_m3_run.sh --n 1 --sequence carryon`): attach message `attached measured pickup_box_0001_carryon`; fail code `NO_FEASIBLE_ROUTE`. Five unknown atlas slots, each `no IK goals refined for the given targets`. World TCP targets near `(-2.06, 1.03..1.23, 0.83)`. Stack stopped (`stack_stop`, residual processes none).

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run10_20261004/trials.jsonl`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run10_20261004/dumps/box_00_paths/candidates.json`
- `docs/agents/eng/2026-10-04_1255_st09-i-run9-attach-revision.md`
