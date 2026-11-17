# 2026-10-16 -- Bounded Cartesian deviation discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussed replacing selected exact Cartesian segments with a bounded spatial
corridor and a soft reference-path cost. No implementation, dispatch or
simulation. Cartesian interpolation between supplied waypoints does not search
for an obstacle detour. More intermediate waypoints can form a curved/polyline
reference, but these must themselves be selected and checked.

Use a joint path q(s), a phase-specific Cartesian position envelope around
the nominal segment, independent orientation limits, fixed task endpoints and
full robot/payload collision validation. Penalize lateral deviation and joint
roughness within the envelope. Define progress monotonically where the task
requires it; ensure final endpoint tolerance is met regardless of Cartesian
fraction. Position envelope compliance alone does not ensure load clearance,
IK continuity, singularity margin or executable tracking.

First study TRAVERSE or the outer portion of INSERT on frozen requests with
documented Cartesian-path failures. Preserve near-contact descent and initial
post-release separation as tightly constrained phases. Use actual local payload
clearance to bound deviations; example 10/20/40 mm sweep values are experimental
parameters, not approved safety margins. Keep orientation fixed in the first
experiment to isolate positional freedom. A passage narrower than the payload
plus required clearance cannot be made feasible by path curvature alone.

Implementation alternatives: a few deterministic intermediate-waypoint
alternatives using the existing Cartesian builder, or joint-space planning
with explicit position/orientation constraints, optionally trajectory
optimization. The latter needs an actual constrained sampler/solver and can
be slower in narrow corridors. Straight-path failure is not proof of endpoint
unreachability; additional search freedom is not proof of faster computation.
Do not attribute prior PORTAL_TRANSIT -2 failures or RTF collapse to Cartesian
restriction without stage evidence.

Compare unchanged straight baseline versus corridor alternatives using identical
start, goal, attachment and frozen scene. Measure certified valid-route yield,
wall time, MoveGroup/Cartesian calls, maximum deviation, minimum clearance,
joint/singularity margins and endpoint error. Certify the final interpolated and
retimed trajectory, not only new waypoints. Do not treat a lower Cartesian
fraction threshold as the implementation of positional tolerance.

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/moveit_edge_adapter.py
- https://moveit.picknik.ai/main/api/html/classMoveGroupInterface.html
- https://moveit.picknik.ai/humble/doc/how_to_guides/using_ompl_constrained_planning/ompl_constrained_planning.html
- https://moveit.picknik.ai/main/doc/concepts/motion_planning.html
