# 2026-10-19 -- Joint grasp and placement feasibility discussion

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design proposal only, no product changes or runs. Parameterize a box-relative grasp G by measured top-surface coordinates and permitted yaw/tilt; keep target box orientation distinct from tool-relative yaw. Search jointly for pickup and placement validity, using cheap rigid-tool/payload screening, multiple IK branches with full-state collision checks, continuous local approach/lift/insertion/release-retreat segments, and an OMPL transit connection. Reverse construction G = inverse(world_from_place_box) * world_from_place_tcp proposes candidates but must intersect the measured pickup constraints. Accepted results retain witnessed joint configurations and validated paths bound to snapshot/model/observation identity; bounded failures are inconclusive, not proof of geometric infeasibility. Nominal prefetch is provisional until actual dimensions, pickup pose and attachment are available. Current prior compute source explicitly performs rigid-tool critical-pose checks, not arm IK or full route certification. This discussion does not supersede pinned acceptance or authorize implementation.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior.py`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
