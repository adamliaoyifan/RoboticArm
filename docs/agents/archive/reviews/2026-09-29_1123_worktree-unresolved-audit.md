# 2026-09-29 -- Worktree unresolved-task audit

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

The dirty worktree is not ready to merge or certify. The highest-priority
defect is a directly reproduced `SelectPlacePath` response failure:
`write_joint_knots` assigns `_joint_knots` on a slots-based generated
`MotionSegment` and raises `AttributeError`. The scored driver still bypasses
that service and selects in-process, so the service advertised as the
production path has no behavioral coverage. The newest scored campaign is
only partial (two physical placements out of three; the third transit has no
high-carry path), and OCC-1 still misses its coverage/floor-through gates.

Atlas identity is also incomplete: runtime callers provide the scene hash but
not the URDF hash, the selector node loads only the default atlas config, and
the simulation atlas predates the Mid-360 collision body now in the URDF.
Real-scenario verification/commit/orchestration, the place-only measured-height
fixture decision, and deferred dynamic-suction hardware/integration gates stay
open independently.

## Risks

- A successful build and ROS-free unit suite can mask the selector service
  crash because no test constructs its response with a generated ROS message.
- The 2026-09-27 campaign reports two reached placements in `suite.json`, but
  both remain `COVERAGE_LOW`; `summary.json` correctly counts zero accepted
  placements for the combined gate.
- Current 2026-09-29 selector/arm-clearance edits have no later scored Gazebo
  evidence. Do not infer that the third-box frontier is fixed.
- Deleting tracked reachability reports leaves at least one historical result
  pointer to `packing_replay_floor_first.yaml` broken.

## Pointers

- `src/luggage_planning/luggage_planning/place_selection_client.py`
- `src/luggage_planning/scripts/trajectory_selector_node.py`
- `docs/status/evidence/motion_occ/2026-09-27_trajsel_n3_v2/GATES.md`
- `docs/architecture/real_scenario.md`
- `docs/agents/discuss/OPEN.md`
