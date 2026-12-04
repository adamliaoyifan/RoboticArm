# 2026-09-17 -- Commit real-deployment work onto master

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Committed the 2026-09-16/17 real-deployment work onto local `master` as five
topic commits. Production pick remains `execution_backend:=waypoint`. Nothing
was pushed to `origin/master`.

## Pointers

- `ffff883` `feat(executor): add opt-in ServoJ path without changing production waypoint`
- `f49617b` `feat(planning): split hardware_pick into perception and planning roles`
- `11671d8` `eval(perception): score pickup XY strategies against manual labels`
- `e396c01` `docs(hardware): record real-cell pickup, split launch, and ServoJ gates`
- `faf5803` `docs(agents): cancel PF-R7 G10 and drop closed mailbox rows`
- `docs/hardware/real_deployment_pickup_control.md`
- Verification: `python3 -m pytest -q src/luggage_planning/test/test_hardware_pick_launch.py`
- Verification: `PYTHONPATH=src/luggage_perception python3 -m pytest -q src/luggage_perception/test/eval/test_pickup_xy_benchmark.py`
- Verification: `PYTHONPATH=deployment_ws/src/elfin_trajectory_executor python3 -m pytest -q deployment_ws/src/elfin_trajectory_executor/test/test_hardware_safety.py`
