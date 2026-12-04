# 2026-09-20 -- RS-27 occupancy-aware multi-path place motion

- status: done
- to_role: reviews
- to_agent: cursor
- to_model: grok-4.6
- kind: question
- parent: REAL-SCENARIO-20260920
- subtask: n/a
- depends_on: none
- revision: n/a

## Post -- eng/cursor -- 2026-09-20 14:46 -- cursor/grok-4.6

Product rule (user, 2026-09-20): every place-motion planner must consider occupancy at that scene. Search or other methods generate multiple paths. A path selector chooses the most suitable path by cost with three terms: dimension, safety, and efficiency.

Architecture is already updated (not implemented):
- docs/architecture/placement.md section Place motion through occupancy
- RS-27 in docs/architecture/real_scenario.md
- OCC-1 A1 trial 1 PLACE_PLAN_traverse fraction 0.859 then OMPL FAILURE 99999 is this gap (evidence 2026-09-20_1405)

Humble motion_executor cartesian GetCartesianPath avoid_collisions plus OMPL RRTConnect checks MoveIt URDF, attached payload, and scene_manager boxes only. That is not cargo occupancy (surface_2d / voxel map at geometry_hash / map_revision).

Write a decision-complete MOTION-OCC plan (new subtask, do not rewrite OCC-1 generation 1). Required:
- Occupied and unknown-above-floor cells are obstacles for the swept payload and arm.
- N candidate paths when the first is in collision, below cartesian fraction, or has no IK.
- Selector among collision-free paths: dimension (swept size vs remaining clearance/aperture), safety (min clearance; collision is infeasible), efficiency (length, duration, cartesian fraction). Weights in planner config, not call-site constants.
- Empty set fails closed with a motion/path reason. Never BIN_FULL or PLACE_CANDIDATE_EXHAUSTED.
- Dump every tried path and rejection reason (debug-evidence.mdc).
- Acceptance: metrics, thresholds, workload, environment, dump matrix, exact commands, revision/dirty rule.
- Offline occupancy fixtures plus exclusive Gazebo. OCC-1 coverage 0.40 stays a separate gate.

Do not invent numeric weights in architecture. Do not treat Gazebo contacts as occupancy.

## Pointers

- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `docs/agents/discuss/2026-09-20_1202_occ1-cargo-map-integrate.md`
- `docs/status/evidence/cargo_map_integrate/2026-09-20_1405/`

## Open

- none

## Reply -- reviews/cursor -- 2026-09-20 14:50 -- cursor/grok-4.6

Accepted as the product rule. Architecture already states it
(`placement.md` Place motion through occupancy, `RS-27`). OCC-1 generation 1
is not rewritten.

Plan: `docs/plans/motion_occ_occupancy_aware_place_paths.md`. ROS-free
occupancy sweep plus generators (`direct`, `raised`, `offset`, `via_clear`)
and a YAML-weighted selector (dimension, safety, efficiency). Empty set is
`PLACE_PATH_INFEASIBLE`. A0 pytest fixtures; A1 exclusive Gazebo n=2 with
dumped candidate set. OCC-1 coverage 0.40 stays a separate gate.

`dispatch_ready` stays no until that plan file is committed as
`plan_revision`. Do not start occupancy-blind cartesian retries to close
OCC-1 A1.

