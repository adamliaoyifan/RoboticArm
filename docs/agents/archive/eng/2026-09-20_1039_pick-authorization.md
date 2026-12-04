# 2026-09-20 -- Pick authorization wait-then-fail-closed

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Humble pick now requires `height_source=MEASURED_SUPPORT`. TOP_ONLY still
succeeds on `DetectLuggage` but cannot authorize grasp, MoveIt AABB, or
`ComputePlacement`. Drivers wait then fail closed (`DETECT_FULL_GEOMETRY_REQUIRED`);
`REOBSERVE` is recorded with no executor. One exclusive `pick_retreat` n=3
vacuum run had zero unauthorized picks; trial 0 exercised WAIT then AUTHORIZE.

## Changed

- `src/luggage_planning/luggage_planning/pick_authorization.py`
- `src/luggage_planning/test/test_pick_authorization.py`
- `src/luggage_planning/luggage_planning/pickup_collision.py`
- `src/luggage_planning/test/test_pickup_collision.py`
- `src/luggage_planning/scripts/hardware_pick_driver.py`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
- `src/luggage_perception/luggage_perception/eval/site_pick_replay.py`
- `docs/architecture/real_scenario.md`
- `docs/architecture/placement.md`

## Verification

- `python3 -m pytest src/luggage_planning/test/test_pick_authorization.py src/luggage_planning/test/test_pickup_collision.py`: pass (18).
- Planning package pytest 406; perception non-eval 624; packing 99 after live fixtures used `height_source=1`.
- Exclusive sim `ROS_DOMAIN_ID=7`, one `/clock` publisher, YOLO ~15 Hz: `pick_retreat --n 3 --use-vacuum` detect/plan/retreat/pick 100%. `scripts/stop_sim.sh` then residuals none.

## Result

- outcome: pass (worktree dirty at `8ec1b33`; not a task commit)
- Gate: 0 `BuildMotionSequence` while unauthorized; WAIT evaluated; REOBSERVE `not_evaluated`; increment C not triggered.

## Pointers

- `docs/status/evidence/pick_authorization/2026-09-20_sim/manifest.json`
- `docs/status/evidence/pick_authorization/2026-09-20_sim/scored_summary.json`
- `docs/architecture/real_scenario.md`
