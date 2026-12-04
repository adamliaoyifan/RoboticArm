# 2026-11-20 -- Retreat headroom and escape feasibility

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User asks whether panel-down headroom and retreat can be optimized. Source review:
joint_operation/place_targets.py preserves release orientation and raises the
retreat target along container +Z by clearance+EXIT_EXTRA_LIFT_M. With no corridor
height input, defaults are0.15+0.10m above release tool pose. Native local checking
already checks incoming/outgoing arm paths and switches released cargo into the
world; this is not a missing full-arm-collision-check claim.

Design direction: solve escape connectivity jointly with placement, grasp and
arm configuration. Static panel-down height is a useful necessary check for a
chosen configuration, not a sufficient path certificate. Use full installed
panel/wrist/camera/arm geometry transformed into container coordinates, relevant
ceiling/chamfer geometry and existing margins. Coordinate heights are container
absolute; headroom/required swept height are sizes. No new thresholds proposed.

Evaluate bounded alternatives: verified separation from released cargo, then
outward motion at feasible height, with reorientation only after geometric
clearance; retain vertical retreat as one option. Carrying and released states
have different geometry and support/contact obligations. Do not route the empty
tool as though it still carried the box, or remove the released box from the scene.
An external escape region and continuous certified joint path are required;
one reachable elevated endpoint does not establish egress.

Keep cheap geometric necessary checks in candidate admission; bounded departure
alternatives in the motion owner; released-state/current-map validation in its
existing owner. Do not duplicate arm IK in the packing scorer. Compare current
and alternate retreats on identical archived scenes, including narrow headroom,
neighbours, chamfer, alternate IK and map changes. Measure path feasibility,
full-arm clearance, swept headroom, joint travel, planning and motion times.

g4 does not prove a ceiling/headroom failure: its native diagnostic reports
camera_link collision with an occupancy object in future place_retreat after
map13→321. Validate that obstacle's provenance and replay before attributing
the failure to fixed vertical retreat. Held-payload recovery is a separate
stateful problem; no blind release/retry or margin reduction follows from this
design discussion. No product edits or live runs.

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/place_targets.py`
- `src/luggage_planning/luggage_planning/place/waypoint_generator.py`
- `src/luggage_planning/src/grasp_local_check_node.cpp`
- `docs/agents/reviews/2026-11-20_0956_packing-g4-admission-review.md`
