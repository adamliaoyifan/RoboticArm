# 2026-11-27 -- bound payload target prefilter

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O2-PREFILTER
- base_revision: 4d6571200c663938f47903bb27e7f960d8e4f101
- started_at: 2026-11-27T16:36:34+08:00
- completed_at: 2026-11-27T16:48:13+08:00

## Summary

Added a current-request world BOX target collision proof before native endpoint
IK, plus a public preparation hook before native quota charging. Native residual
tolerances are accounted for without modifying submitted collision geometry.

## Requirement

O2 exact-scene/conservative-payload prefilter:107 historical release negatives,
independent native legal controls with zero false rejection, ACM/pose/dimensions/
identity behavior, no Atlas or timeout unreachability veto, preserved evidence.
Same root owner claimed Q-20261127-1; this is its independent delegated unit.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation/target_geometry_prefilter.py`
- `src/luggage_planning/luggage_planning/joint_operation/endpoints.py`
- `src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py`
- `docs/architecture/placement.md`

## Verification

- With ROS Humble + frozen G7 install, current source PYTHONPATH and
  `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`: `python3 -m pytest -q src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py src/luggage_planning/test/test_joint_operation_endpoints.py`:51 passed.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/prefilter/replay_archived.py`:128 requests replayed;107/107 terminal release overlaps identified;19 native-valid controls, zero false rejection.
- `git diff --cached --check -- docs/architecture/placement.md src/luggage_planning/luggage_planning/joint_operation/endpoints.py src/luggage_planning/luggage_planning/joint_operation/target_geometry_prefilter.py src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py`:pass.
- New native/Gazebo/live runs:not run; read-only archives satisfy this unit's
  independent native controls. Root retains whole-chain acceptance ownership.

## Result

Pass at `f40d2e1ef8f45c4867f8a04054a564574bb6f663` for this unit. Root integrates
the public prefilter into candidate scheduling before quota/yield accounting.
No global reachability, capacity or success-rate improvement is claimed.

## Pointers

- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/prefilter/REPORT.md`
