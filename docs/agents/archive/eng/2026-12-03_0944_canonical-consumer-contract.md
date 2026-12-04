# 2026-12-03 -- Canonical map consumer contract clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source audit: the canonical cargo consumer guard predates the standard colcon layout work. Original lineage commit `539a626c` introduced it on 2026-12-02; code-only publication `5dd3b73a` already contains it. The boolean is a local reader capability/configuration declaration, not an OCC write permission or physical geometry certificate. Observer capture reads cargo under the same lease and refuses nonempty canonical cargo when the flag is false. Driver return planning omitted the flag; the current wiring helper derives it from the frozen canonical search selection. Existing downstream identity/scene validation remains required. The user's single-box FIRST_CERTIFICATE / 28-slot record must not be conflated with the separate three-box second-box SLOTS_CAP / 32-slot failure.

## Pointers

- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_mapping/luggage_mapping/observer.py`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/luggage_planning/joint_operation/map_inputs.py`
- `build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_gazebo/luggage_gazebo/operation_driver_map.py`
- `docs/status/STANDARD_COLCON_CLOSURE_20261203.md`
