# 2026-09-21 -- Carry lift from cargo tops

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Place-carry hover Z is no longer a fixed 0.15 m / `raised_0.10` bump from the slot contact. It is `occupied_top + payload_height + margin`, clamped so the wrist/camera stack stays under the inner lid. Sweep treats a gap smaller than the 20 mm collision pad as infeasible, which is the trial_01 class of failure.

## Pointers

- `src/luggage_planning/luggage_planning/occupancy_place_paths.py`
- `src/luggage_planning/config/place_path_selector.yaml`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `docs/status/evidence/motion_occ/2026-09-20_2032/dumps/trial_01_PLACE_PLAN_transit/replay/moveit_diagnosis.json`
