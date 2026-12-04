# 2026-10-16 -- First complete motion and release, map confirmation fails

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed measured corridor wiring. Exclusive corridor_cycle01 at 804ef849 produced native-certified complete eight-edge route, adopted measured noncentral C058_048 grasp, executed 8/8 segments, released and retreated/home. Simulation diagnostic rest-position errors XY .000719 m, Z -.000868 m, inside container, drift .0000361 m. This is one non-scored motion success, not F3 completion. Final MAP_CONFIRMATION_REQUIRED: depth integration reports MAP_FILTERED, zero footprint hits and no confirmed expected occupancy height, despite state-machine VERIFIED label. Full functional gate remains failed. Owned sim stopped after ~199 s, domain 7 empty.

Evidence shows selected container slot quaternion identity but depth crop yaw_container 1.5708 and command_size .55/.4/.25. Source motion_occ_eval_driver v1 slot view transforms position to base but writes container yaw as base yaw; _placed_box_container subtracts container-base yaw again. It also prioritizes release physics command_size over measured dimensions. These are concrete next diagnosis/fix targets, not proof they alone explain all depth filtering. Preserve depth arrays/images/TF/bag and replay before another live run. No GT-fed occupancy or speedup claim. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/corridor_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/corridor_cycle01/cert_boundaries/cert_response_6.json`
- `docs/status/evidence/placement_prior/g1/corridor_cycle01/cycle/trials.jsonl`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py`
