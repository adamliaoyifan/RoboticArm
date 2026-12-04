# 2026-09-16 -- Real Deployment Pickup Control

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Implemented the direct user plan for real deployment classification: role-gated
hardware pick launch, documented all-in-one and split deployment, added an
offline pickup-XY benchmark scorer, and added a guarded `servo_j` executor
backend while keeping `waypoint` as the production default.

## Pointers

- `src/luggage_planning/launch/hardware_pick.launch.py`
- `docs/hardware/real_deployment_pickup_control.md`
- `src/luggage_perception/luggage_perception/eval/pickup_xy_benchmark.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/huayan_interface.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/trajectory_executor_node.py`
- Verification: `python3 -m pytest -q src/luggage_planning/test/test_hardware_pick_launch.py`
- Verification: `PYTHONPATH=src/luggage_perception python3 -m pytest -q src/luggage_perception/test/eval/test_pickup_xy_benchmark.py`
- Verification: `PYTHONPATH=deployment_ws/src/elfin_trajectory_executor python3 -m pytest -q deployment_ws/src/elfin_trajectory_executor/test/test_hardware_safety.py`
- Verification: `python3 -m py_compile ...` on edited Python files
