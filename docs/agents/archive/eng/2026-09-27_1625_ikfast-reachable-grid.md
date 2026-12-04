# 2026-09-27 — IKFast reachable grid written

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Sampled tool-down IKFast solutions for the Elfin S20 suction contact and
stored them in the layout from
`docs/agents/eng/2026-09-24_1521_reachable-grid-design.md`. The Gazebo stack
from 2026-09-24 was still running, so this did not stop it. Sampling used
the already built `fixed-openrave:ikfast` solver.

## Pointers

- `src/luggage_planning/data/reachability_ikfast/workspace_ikfast.npz`
- `src/luggage_planning/data/reachability_ikfast/task_reachable.npz`
- `src/luggage_planning/data/reachability_ikfast/task_reachable.yaml`
- `docs/agents/eng/2026-09-24_1521_reachable-grid-design.md`

## Result

Of 312650 tool-down poses on a 0.05 m base-frame box, 124562 had a joint
solution inside the URDF limits. After the current `scene_tf` crop into the
container hull, the task grid is `(30, 40, 30, 2)` with 19472 reachable
cells and 48928 interior cells marked unreachable. Opening is `-X`, so
depth index `29` is the back wall.

`transit_seeds` is a copy of `contact_seeds`. The solver was generated with
`maxcasedepth=1`. OpenRAVE reported no wrong solutions on its 5 tests, and
558 of 800 reachable or marginal cells in the existing 0.15 m atlas land in
a reachable 0.05 m cell. The rest are poses this reduced solver does not
return. Arm-versus-wall collision was not tested.
